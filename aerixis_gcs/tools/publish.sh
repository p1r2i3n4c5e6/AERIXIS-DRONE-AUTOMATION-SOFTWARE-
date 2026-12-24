#!/usr/bin/env bash
# Give a new version to everybody who installed AERIXIS Mission Control (2026-12-24).
#
#   tools/publish.sh push "Fixed: the map jumped"   every day: copy the program into the repository folder, commit and push it.
#                                                   GitHub then builds it, installs it on a real Windows, and offers it as a TEST
#                                                   version on the Updates page. The message becomes the feature list: start each line
#                                                   with New:, Better:, Fixed: or Security: (chore:, docs:, test: are not shown).
#   tools/publish.sh stable                         a STABLE version for everybody: number from VERSION, text from CHANGELOG.md
#   tools/publish.sh status                         what is published now, and how the last builds went
#   tools/publish.sh setup                          once: the automatic build, the place of the update lists, the test key at GitHub
#
#   --dry-run   shows every command that would change something on GitHub, and runs none of them. The repository folder stays as it is.
#   --yes       no questions (for the build server)
#
# Folder of the repository: $AERIXIS_REPO (default ~/AERIXIS_github), the program lies in its aerixis_gcs/ folder.
# Stable versions are signed with a key that never leaves this computer (~/AERIXIS_backups/keys). Keep a second copy of it:
# without it, installed copies can never be updated again.
set -euo pipefail
GCS="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)"
REPO_DIR="${AERIXIS_REPO:-$HOME/AERIXIS_github}"
FEED_STABLE=$(awk '$1 == "stable" {print $2}' "$GCS/backend/data/update_feed.txt")
FEED_TEST=$(awk '$1 == "test" {print $2}' "$GCS/backend/data/update_feed.txt")
REPO=$(sed -E 's#^https://github.com/([^/]+/[^/]+)/.*#\1#' <<<"$FEED_STABLE")
LISTS=updates                                  # the fixed release that holds the two update lists
WORKFLOW=aerixis-gcs.yml
DRY=0; YES=0; ARGS=()
for a in "$@"; do case "$a" in --dry-run) DRY=1 ;; --yes) YES=1 ;; *) ARGS+=("$a") ;; esac; done
set -- "${ARGS[@]:-}"

say() { printf '\n== %s\n' "$*"; }
die() { echo "$*" >&2; exit 1; }
outward() {                                     # anything other people can see goes through here
  if [ "$DRY" = 1 ]; then printf 'would run:'; printf ' %q' "$@"; echo; else "$@"; fi
}
ask() {
  [ "$YES" = 1 ] || [ "$DRY" = 1 ] && return 0
  read -r -p "$1 [y/N] " answer; [[ "$answer" =~ ^[Yy] ]] || die "Stopped. Nothing was published."
}
feed() { python3 "$GCS/tools/make_feed.py" "$@"; }
hub_git() { git -c 'credential.https://github.com.helper=' -c 'credential.https://github.com.helper=!gh auth git-credential' "$@"; }      # signs in like gh
private_repo() { [ "$(gh api "repos/$REPO" --jq .private 2>/dev/null)" = true ]; }
CLOSED="$REPO is private: only its owner can download from it, and no installed copy can see an update there."

# Pairing tokens, PINs and keys must never reach GitHub. Names the files that look like it, in all that is not there yet: also in
# commits that were made earlier and never sent.
private_things() {
  local names='(^|/)(fleet[^/]*\.json|accounts\.json|onboard\.env|[^/]*\.(key|jks|pass|pem))$' commit
  local but=(--and --not -e 'AS2_PANEL_PIN=change-me')      # what the example file says
  local lines='"token"[[:space:]]*:[[:space:]]*"[^"]{8,}|BEGIN (RSA |EC |OPENSSH |ENCRYPTED )?PRIVATE KEY|AS2_PANEL_PIN=[0-9a-zA-Z]|gh[pousr]_[A-Za-z0-9]{30,}|github_pat_[A-Za-z0-9_]{30,}'
  git diff --cached --name-only --diff-filter=d | grep -E "$names" || true
  git diff --cached --name-only --diff-filter=d -z | xargs -0 -r git grep --cached -lE -e "$lines" "${but[@]}" -- || true
  for commit in $(git rev-list origin/main..HEAD); do
    git diff-tree --no-commit-id -r --name-only --diff-filter=d "$commit" | grep -E "$names" || true
    git diff-tree --no-commit-id -r --name-only --diff-filter=d -z "$commit" | xargs -0 -r git grep -lE -e "$lines" "${but[@]}" "$commit" -- || true
  done
}

# The repository holds exactly what belongs to the program (its own .gitignore decides): files that are gone, old copies and settings
# leave it, and a file that the ignore list of the repository would hold back (*.zip) still gets in. On the disk only files go that
# git can bring back: anything else in that folder stays there, and is not sent.
stage_program() {
  local work f; work=$(mktemp -d); mkdir "$work/empty"
  local copy=(rsync -a --filter=':- .gitignore' --exclude '.git/')
  "${copy[@]}" -n -8 --out-format='aerixis_gcs/%n' "$GCS/" "$work/empty/" | grep -v '/$' | LC_ALL=C sort > "$work/program"
  git -c core.quotePath=false ls-files aerixis_gcs | LC_ALL=C sort > "$work/tracked"
  LC_ALL=C comm -23 "$work/tracked" "$work/program" > "$work/leaves"
  "${copy[@]}" "$GCS/" aerixis_gcs/
  xargs -d '\n' -r git add -f -- < "$work/program"
  xargs -d '\n' -r git rm -q -- < "$work/leaves" 2>/dev/null || while IFS= read -r f; do      # one of them was changed by hand: one by one
    git rm -q --ignore-unmatch -- "$f" 2>/dev/null || git rm -q -f --cached --ignore-unmatch -- "$f"
  done < "$work/leaves"
  rm -rf "$work"
}

# Put one version on its list and send the list out: files, version, channel, list address, [file with commit messages]
publish() {
  local files=$1 version=$2 channel=$3 address=$4 commits=${5:-} work name old=() extra=() kind=()
  work=$(mktemp -d); name=$(basename "$address")
  [ -n "$commits" ] && extra=(--commits "$commits")
  [ "$channel" = beta ] && kind=(--prerelease)
  feed notes "$version" --text "${extra[@]}" > "$work/notes"
  mkdir "$work/now"
  if gh release download "$LISTS" -R "$REPO" -p "$name*" -D "$work/now" 2>/dev/null && [ -f "$work/now/$name" ]; then old=(--old "$work/now/$name"); fi
  feed add --channel "$channel" --version "$version" --files "$files" --feed "$work/$name" --url "https://github.com/$REPO/releases/download/v$version" "${old[@]}" "${extra[@]}"
  tail -n +2 "$work/notes" > "$work/text"
  mapfile -t installers < <(find "$files" -maxdepth 1 -type f \( -name "*$version*" ! -name '*.part' \) | sort)
  outward gh release create "v$version" "${installers[@]}" -R "$REPO" --title "$version - $(head -1 "$work/notes")" --notes-file "$work/text" "${kind[@]}" ${TARGET:+--target "$TARGET"}
  # The list last: nobody is offered a file that is not there yet.
  outward gh release upload "$LISTS" "$work/$name" "$work/$name.sig" -R "$REPO" --clobber
  if [ "$DRY" = 0 ] && private_repo; then echo "Not checked from outside: $CLOSED"
  elif [ "$DRY" = 0 ]; then
    sleep 5
    curl -fsSL --retry 3 -o "$work/check.json" "$address" && curl -fsSL --retry 3 -o "$work/check.json.sig" "$address.sig" && feed check "$work/check.json"
  fi
  rm -rf "$work"
}

case "${1:-}" in
  setup)
    [ -d "$REPO_DIR/.git" ] || die "No repository in $REPO_DIR"
    say "1/3 The automatic build, in $REPO_DIR/.github/workflows/$WORKFLOW"
    if [ "$DRY" = 1 ]; then echo "would copy it there"; else mkdir -p "$REPO_DIR/.github/workflows"; cp "$GCS/tools/github/$WORKFLOW" "$REPO_DIR/.github/workflows/$WORKFLOW"; fi
    say "2/3 The place of the update lists: release '$LISTS' of $REPO"
    gh release view "$LISTS" -R "$REPO" >/dev/null 2>&1 && echo "there already" || {
      ask "Create the release '$LISTS' in $REPO (everybody can see it)?"
      outward gh release create "$LISTS" -R "$REPO" --prerelease --title "Update lists" \
        --notes "Installed copies of AERIXIS Mission Control read the two signed lists here. Nothing to download by hand: see the other releases."
    }
    say "3/3 The key for test versions, as GitHub secret AERIXIS_TEST_KEY"
    KEY="${AERIXIS_KEYS:-$HOME/AERIXIS_backups/keys}/aerixis_update_test.key"
    [ -f "$KEY" ] || die "No key yet: tools/make_feed.py keys"
    ask "Store the TEST signing key as a secret of $REPO? (The stable key stays here.)"
    if [ "$DRY" = 1 ]; then echo "would run: gh secret set AERIXIS_TEST_KEY -R $REPO < (test key file)"; else gh secret set AERIXIS_TEST_KEY -R "$REPO" < "$KEY"; fi
    echo; echo "Ready. Next: tools/publish.sh push \"New: ...\"" ;;

  push)
    MESSAGE=${2:-}; [ -n "$MESSAGE" ] || die 'Say what is new: tools/publish.sh push "Fixed: the map jumped"'
    [ -d "$REPO_DIR/.git" ] || die "No repository in $REPO_DIR"
    [ "$(git -C "$REPO_DIR" rev-parse --abbrev-ref HEAD)" = main ] || die "$REPO_DIR is not on the branch main"
    git -C "$REPO_DIR" diff --cached --quiet || die "$REPO_DIR has staged changes of its own: commit them first"
    hub_git -C "$REPO_DIR" fetch -q origin main
    [ "$(git -C "$REPO_DIR" rev-list --count HEAD..origin/main)" = 0 ] || die "GitHub is ahead of $REPO_DIR: run git pull there first"
    BUILD=0; if [ -f "$REPO_DIR/.github/workflows/$WORKFLOW" ]; then BUILD=1; fi      # after "setup"
    if [ "$DRY" = 1 ]; then              # a trial plays everything in a copy that is thrown away
      TRIAL=$(mktemp -d); trap 'rm -rf "$TRIAL"' EXIT
      git clone -q --shared --no-checkout "$REPO_DIR" "$TRIAL/repo"
      git -C "$TRIAL/repo" update-ref refs/remotes/origin/main "$(git -C "$REPO_DIR" rev-parse origin/main)"
      git -C "$TRIAL/repo" reset -q; REPO_DIR=$TRIAL/repo
    fi
    cd "$REPO_DIR"
    say "Copying the program (without settings, tokens, records and logs)"
    stage_program
    if [ "$BUILD" = 1 ]; then mkdir -p .github/workflows; cp "$GCS/tools/github/$WORKFLOW" .github/workflows/; git add ".github/workflows/$WORKFLOW"; fi
    PRIVATE=$(private_things)
    if [ -n "$PRIVATE" ]; then git reset -q; die "Stopped, nothing was sent. These look private (a token, a PIN or a key inside):
$PRIVATE"; fi
    if git diff --cached --quiet; then echo "Nothing changed since the last commit."; else git diff --cached --stat | tail -15; fi
    echo; git log --oneline origin/main..HEAD | sed 's/^/not on GitHub yet: /'
    ask "Commit this and push it to $REPO$(private_repo && echo ' (private)' || echo ', where everybody can read it')?"
    if [ "$DRY" = 1 ]; then echo "would run: git commit and git push origin main"; exit 0; fi
    git diff --cached --quiet || git commit -q -m "$MESSAGE"
    hub_git push origin main
    echo "Pushed. GitHub builds and tests it now (about ten minutes): https://github.com/$REPO/actions"
    if private_repo; then echo "Note: $CLOSED"; fi ;;

  stable)
    VERSION=$(tr -d '[:space:]' < "$GCS/VERSION")
    [[ "$VERSION" =~ ^[0-9]+\.[0-9]+\.[0-9]+$ ]] || die "VERSION must be like 1.5.0 for a stable version, not $VERSION"
    feed notes "$VERSION" --text || die "Write the part for $VERSION in CHANGELOG.md first"
    if private_repo; then die "Stopped, nothing was published. $CLOSED"; fi
    gh release view "v$VERSION" -R "$REPO" >/dev/null 2>&1 && die "Version $VERSION is published already. Raise the number in VERSION."
    say "Did GitHub test this on a real Windows?"
    gh run list -R "$REPO" -w "$WORKFLOW" -L 3 2>/dev/null || echo "No build on GitHub yet: this version was never installed on a real Windows."
    say "Tests"; bash "$GCS/tools/run_tests.sh"
    say "Installers"; [ -e "${AERIXIS_BACKUPS:-$HOME/AERIXIS_backups}/releases/v$VERSION" ] || bash "$GCS/tools/release.sh"
    ask "Publish $VERSION as a STABLE version for everybody who installed AERIXIS?"
    TARGET=main publish "${AERIXIS_BACKUPS:-$HOME/AERIXIS_backups}/releases/v$VERSION" "$VERSION" stable "$FEED_STABLE"
    echo "Now raise VERSION for the next one." ;;

  ci)   # only on the build server: $2 folder with the installers, $3 version
    [ -n "${AERIXIS_TEST_KEY:-}" ] || { echo "::warning::No secret AERIXIS_TEST_KEY: the installers are attached to this run, but not offered as an update (tools/publish.sh setup)."; exit 0; }
    COMMITS=$(mktemp); SINCE=$(git -C "$GCS" describe --tags --abbrev=0 --match 'v*-beta.*' HEAD^ 2>/dev/null || true)
    RANGE=(-1); if [ -n "$SINCE" ]; then RANGE=("$SINCE..HEAD"); fi      # everything since the last test version
    git -C "$GCS" log --format='%B' "${RANGE[@]}" -- . | grep -vE '^\s*$|^(Co-Authored-By|Signed-off-by):' > "$COMMITS" || true
    TARGET=$(git -C "$GCS" rev-parse HEAD) publish "$2" "$3" beta "$FEED_TEST" "$COMMITS" ;;

  status)
    if private_repo; then say "$CLOSED"; fi
    say "Versions people can see"; gh release list -R "$REPO" -L 12
    WORK=$(mktemp -d); trap 'rm -rf "$WORK"' EXIT
    for address in "$FEED_STABLE" "$FEED_TEST"; do
      say "$(basename "$address")"
      if curl -fsSL -o "$WORK/f.json" "$address" 2>/dev/null && curl -fsSL -o "$WORK/f.json.sig" "$address.sig" 2>/dev/null; then feed check "$WORK/f.json"; else echo "nothing published yet"; fi
    done
    say "Last builds"; gh run list -R "$REPO" -w "$WORKFLOW" -L 5 2>/dev/null || echo "no automatic build yet (tools/publish.sh setup)" ;;

  *) sed -n '2,20p' "${BASH_SOURCE[0]}" | sed 's/^# \{0,1\}//' ;;
esac
