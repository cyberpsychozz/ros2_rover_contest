'use strict';
// A QR code can carry the passcode as /login#passcode: the part after # is never sent to a server by itself.
if (location.hash.length > 1 && !location.search) {
  const passcode = decodeURIComponent(location.hash.slice(1));
  history.replaceState(null, '', '/login');
  document.getElementById('p').value = passcode;
  document.querySelector('form').submit();
}
