// Each contribution gallery stays inline and reuses the standard 4:3 media size.
document.querySelectorAll('[data-contribution-gallery]').forEach(gallery => {
  const frames = [...gallery.querySelectorAll('figure')];
  const buttons = [...gallery.querySelectorAll('[data-gallery-index]')];
  buttons.forEach((button, index) => {
    button.addEventListener('click', () => {
      frames.forEach((frame, i) => { frame.hidden = i !== index; });
      buttons.forEach((control, i) => control.setAttribute('aria-pressed', String(i === index)));
    });
  });
});
