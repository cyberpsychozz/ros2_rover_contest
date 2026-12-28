'use strict';
// Slides: arrows, space, click (left third goes back) or swipe. F is full screen. /presentation#5 opens slide 5.
const slides = [...document.querySelectorAll('#stage > section')];
const stage = document.getElementById('stage');
let at = 0;

function show(n) {
  at = Math.max(0, Math.min(slides.length - 1, n));
  slides.forEach((slide, i) => {
    slide.classList.toggle('on', i === at);
    const video = slide.querySelector('video');
    if (!video) return;
    if (i === at) { video.currentTime = 0; video.play().catch(() => {}); } else video.pause();
    if (i === at + 1) video.preload = 'auto';   // the next clip is ready before its slide opens
  });
  history.replaceState(null, '', '#' + (at + 1));
}

function fit() {
  const scale = Math.min(innerWidth / 1920, innerHeight / 1080);
  stage.style.transform = `translate(${(innerWidth - 1920 * scale) / 2}px, ${(innerHeight - 1080 * scale) / 2}px) scale(${scale})`;
}

const fromLink = () => show((parseInt(location.hash.slice(1), 10) || 1) - 1);

addEventListener('resize', fit);
addEventListener('hashchange', fromLink);
addEventListener('keydown', (e) => {
  if (e.ctrlKey || e.metaKey || e.altKey) return;
  if (['ArrowRight', 'ArrowDown', 'PageDown', 'Space', 'Enter'].includes(e.code)) { e.preventDefault(); show(at + 1); }
  else if (['ArrowLeft', 'ArrowUp', 'PageUp', 'Backspace'].includes(e.code)) { e.preventDefault(); show(at - 1); }
  else if (e.code === 'Home') show(0);
  else if (e.code === 'End') show(slides.length - 1);
  else if (e.code === 'KeyF') document.fullscreenElement ? document.exitFullscreen() : document.documentElement.requestFullscreen?.();
});

let startX = null, swiped = false;
addEventListener('touchstart', (e) => { startX = e.touches[0].clientX; swiped = false; }, { passive: true });
addEventListener('touchend', (e) => {
  const moved = e.changedTouches[0].clientX - startX;
  if (Math.abs(moved) > 50) { swiped = true; show(at + (moved < 0 ? 1 : -1)); }
}, { passive: true });
addEventListener('click', (e) => {
  if (swiped) { swiped = false; return; }
  show(at + (e.clientX < innerWidth / 3 ? -1 : 1));
});

fit();
fromLink();
