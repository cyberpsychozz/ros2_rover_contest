'use strict';
// A QR code can carry the passcode as /login#passcode: the part after # is never sent to a server by itself.
function fromLink() {
  if (location.hash.length < 2) return;
  const passcode = decodeURIComponent(location.hash.slice(1));
  history.replaceState(null, '', '/login');
  document.getElementById('p').value = passcode;
  document.querySelector('form').submit();
}
fromLink();
addEventListener('hashchange', fromLink);   // scanned while this page was already open: the browser does not reload it
