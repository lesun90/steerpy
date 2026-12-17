// Save a file to the reader's computer, or read one from it.
export function exportFile(name, text) {
  const now = new Date();
  const local = new Date(now - now.getTimezoneOffset() * 60000).toISOString();
  const stamp = local.slice(0, 19).replace(/[-:]/g, '').replace('T', '_');
  const fileName = name.replace('.py', `_${stamp}.py`);
  const url = URL.createObjectURL(new Blob([text], { type: 'text/x-python;charset=utf-8' }));
  Object.assign(document.createElement('a'), { href: url, download: fileName }).click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
  return fileName;
}

/** Ask for a file; onLoad(text, fileName) is called if the reader picks one. */
export function importFile(onLoad) {
  const picker = Object.assign(document.createElement('input'), {
    type: 'file',
    accept: '.py,.txt,text/plain,text/x-python',
  });
  picker.addEventListener('change', async () => {
    const [file] = picker.files;
    if (file) onLoad(await file.text(), file.name);
  });
  picker.click();
}
