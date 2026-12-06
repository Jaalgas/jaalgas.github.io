const simulatorFrame = document.getElementById('rover-simulator-frame');
window.addEventListener('message', event => {
  if (!simulatorFrame || event.origin !== location.origin || event.source !== simulatorFrame.contentWindow) return;
  if (event.data?.type === 'rover-simulator:resize' && Number.isFinite(event.data.height)) {
    simulatorFrame.style.height = `${Math.max(400, Math.min(1800, event.data.height))}px`;
  }
});
