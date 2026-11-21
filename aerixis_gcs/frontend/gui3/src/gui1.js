// GUI 1's mission logic, loaded at run time from the GCS server (/ui/js/*.js), so GUI 3 plans
// exactly what GUI 1 plans: the same mission catalogue and texts, the same option ranges, the
// same KML helpers, and the same saved settings (localStorage "as2gcs.*") and assigned trees
// (sessionStorage "as2gcs.assigned", read by GUI 1's Upload page in the same tab).
const BASE = '/ui/js/';
let loading = null;

export function loadGui1() {
  if (!loading) {
    const get = name => import(/* @vite-ignore */ BASE + name);
    loading = Promise.all(['core.js', 'page-plan.js', 'missions.js', 'areadraw.js', 'simarena.js', 'tree.js', 'mapview.js', 'preflight.js'].map(get))
      .then(([core, plan, missions, area, simarena, tree, mapview, preflight]) => ({ core, plan, missions, area, simarena, tree, mapview, preflight }))
      .catch(error => { loading = null; throw error; });
  }
  return loading;
}
