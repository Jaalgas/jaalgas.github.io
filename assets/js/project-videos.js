// Project demonstrations behave like silent, looping animations.
document.querySelectorAll('#projects video').forEach((video) => {
  const keepSilent = () => {
    video.defaultMuted = true;
    if (!video.muted) video.muted = true;
    if (video.volume !== 0) video.volume = 0;
  };
  const play = () => {
    keepSilent();
    const playback = video.play();
    if (playback) playback.catch(() => {});
  };
  video.autoplay = true;
  video.loop = true;
  video.playsInline = true;
  video.controls = false;
  video.removeAttribute('controls');
  video.disablePictureInPicture = true;
  video.disableRemotePlayback = true;
  video.addEventListener('volumechange', keepSilent);
  video.addEventListener('play', keepSilent);
  video.addEventListener('loadeddata', play);
  window.addEventListener('pageshow', play);
  document.addEventListener('visibilitychange', () => {
    if (!document.hidden) play();
  });
  play();
});
