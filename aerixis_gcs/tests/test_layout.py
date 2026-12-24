"""The assistant's round button floats bottom right, above everything else. On 2026-12-24 it lay on the KILL SWITCH, because the rule
that lifts it above the flight bar was written with a weaker selector than the older rule for the same button."""
import re
from pathlib import Path

FRONT = Path(__file__).resolve().parents[1] / 'frontend'
FILES = {'/ui/': FRONT / 'shared/ui', '/gui2/': FRONT / 'gui2'}


def rules(page):
    """(selector, declarations) of every top-level rule in the order this page loads them; rules for special screen sizes left out."""
    html = (FRONT / page / 'index.html').read_text(encoding='utf-8')
    for link in re.findall(r'<link rel="stylesheet" href="([^"?]+)', html):
        place = next((folder / link[len(prefix):] for prefix, folder in FILES.items() if link.startswith(prefix)), None)
        if place is None:
            continue                                            # the map libraries
        css = re.sub(r'/\*.*?\*/', '', place.read_text(encoding='utf-8'), flags=re.S)
        depth, start, selector = 0, 0, ''
        for i, c in enumerate(css):
            if c == '{':
                depth += 1
                if depth == 1:
                    selector, start = css[start:i].strip(), i + 1
            elif c == '}':
                depth -= 1
                if depth == 0:
                    if not selector.startswith('@'):
                        yield selector, css[start:i]
                    start = i + 1


def winning(page, element, name):
    """The value that wins for .copilot.cp2 or .flightbar: more classes win, then the later rule."""
    best = (0, None)
    for selector, body in rules(page):
        found = re.search(r'(?:^|;)\s*' + name + r'\s*:\s*([^;]+)', body)
        for one in selector.split(','):
            classes = re.fullmatch(r'(?:\.[\w-]+)+', one.strip())
            if found and classes and set(one.strip().split('.')[1:]) <= element and one.count('.') >= best[0]:
                best = (one.count('.'), found.group(1).strip())
    return best[1]


def test_the_assistant_button_never_covers_the_kill_switch():
    button = 34                                                 # height of the buttons in the flight bar
    padding = int(re.match(r'(\d+)px', winning('gui1', {'flightbar'}, 'padding')).group(1))
    for page in ('gui1', 'gui2'):
        lifted = winning(page, {'copilot', 'cp2'}, 'bottom')
        assert int(lifted.replace('px', '')) > button + 2 * padding, f'{page}: the button starts {lifted} above the edge, on the flight bar'
        assert int(winning(page, {'toasts'}, 'bottom').replace('px', '')) > button + 2 * padding, f'{page}: messages cover the flight bar'


def test_the_full_window_map_of_gui2_has_one_column():
    """gcs.css puts the map into column 2 (beside the menu). GUI 2 has no menu column: the page fell apart there."""
    css = (FRONT / 'gui2/layout.css').read_text(encoding='utf-8')
    assert re.search(r'\.ops-full \.nx-main\{[^}]*grid-area:2/1', css)
