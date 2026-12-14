// Before first paint (no flash of the wrong theme); a file, not inline, so the page's CSP can forbid inline scripts.
try { if (localStorage.getItem('theme') === 'light') document.documentElement.dataset.theme = 'light'; } catch (e) { /* storage blocked */ }
