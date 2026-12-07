document.documentElement.classList.toggle('embedded', new URLSearchParams(location.search).has('embedded'));
const reportSize = () => {
  if (window.parent !== window) {
    window.parent.postMessage({ type: 'rover-simulator:resize', height: Math.ceil(document.body.getBoundingClientRect().height) }, window.location.origin);
  }
};
new ResizeObserver(reportSize).observe(document.body);
window.addEventListener('load', reportSize);

import('./simulator.js').catch(error => {
  console.error('Simulator initialization failed:', error);
  const fallback = document.getElementById('fallback');
  fallback.hidden = false;
  fallback.textContent = 'The 3D simulator could not start. Use a current browser with WebGL 2 enabled, then reload this page. The portfolio photos and videos remain available.';
  document.getElementById('status').textContent = '3D view unavailable';
  document.getElementById('status').dataset.state = 'warning';
});
