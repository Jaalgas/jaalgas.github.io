const simulatorFrame = document.getElementById('rover-simulator-frame');
const demo = document.getElementById('rover-demo');
const toggle = document.getElementById('rover-demo-toggle');
if (demo && toggle && simulatorFrame) {
  function setOpen(open) {
    demo.hidden = !open;
    toggle.setAttribute('aria-expanded', String(open));
    // Release the 3D scene while the optional demo is closed.
    if (open) simulatorFrame.src = simulatorFrame.dataset.src;
    else simulatorFrame.removeAttribute('src');
  }
  toggle.addEventListener('click', () => setOpen(demo.hidden));
  const rover = demo.closest('.rover-project-group');
  new MutationObserver(() => {
    if (rover.hidden && !demo.hidden) setOpen(false);
  }).observe(rover, { attributes: true, attributeFilter: ['hidden'] });
}
window.addEventListener('message', event => {
  if (!simulatorFrame || event.origin !== location.origin || event.source !== simulatorFrame.contentWindow) return;
  if (event.data?.type === 'rover-simulator:resize' && Number.isFinite(event.data.height)) {
    simulatorFrame.style.height = `${Math.max(400, Math.min(1800, event.data.height))}px`;
  }
});
