// Changes one constant in Python code, such as KI_SPEED = 0.02, and leaves its comment alone.

/** Returns {text, line}: the new code and the line it changed. Null when no line sets this name. */
export function setConstant(source, name, value) {
  const assignment = new RegExp(`^([ \\t]*${name}[ \\t]*=[ \\t]*)([^#\\n]*?)([ \\t]*(?:#.*)?)$`, 'm');
  const found = assignment.exec(source);
  if (!found) return null;
  const before = source.slice(0, found.index);
  const after = source.slice(found.index + found[0].length);
  // a list may go on over the next lines
  const text = before + found[1] + value + (isOpen(found[2]) ? restOfList(after) : found[3] + after);
  return { text, line: before.split('\n').length };
}

const depth = code => (code.match(/[[({]/g) ?? []).length - (code.match(/[\])}]/g) ?? []).length;
const isOpen = code => depth(code) > 0;

/** after: the code behind the list's first line. Returns what comes behind the list. */
function restOfList(after) {
  const lines = after.split('\n');
  let open = 1;
  let i = 1;                     // lines[0] is empty: the end of the first line
  for (; i < lines.length && open > 0; i++) open += depth(lines[i].replace(/#.*/, ''));
  return '\n' + lines.slice(i).join('\n');
}

/** A value as Python writes it: a number, true or false, a plain word, or a list of these. Throws for anything else. */
export function toPython(value, inList = false) {
  if (Number.isFinite(value)) return String(value);
  if (typeof value === 'boolean') return value ? 'True' : 'False';
  if (typeof value === 'string' && /^[\w .-]*$/.test(value)) return `"${value}"`;
  if (Array.isArray(value)) {
    const items = value.map(item => toPython(item, true));
    // a list of tuples, as the lessons write their obstacles
    return inList ? `(${items.join(', ')}${items.length === 1 ? ',' : ''})` : `[${items.join(', ')}]`;
  }
  throw new Error('Only numbers, true, false, plain words and lists of these can be set.');
}
