// A small, safe Markdown renderer for robot docs. Builds DOM nodes (never innerHTML), so raw HTML in a
// document shows as text. Supports headings, paragraphs, lists (two levels), fenced code, inline code,
// bold / italic, links (http(s), relative, #anchors), tables, block quotes and rules.
import { h } from './ui.js';

export const slug = (s) => String(s).toLowerCase().replace(/[`*_~]/g, '').replace(/[^\w\s-]/g, '').trim().replace(/\s+/g, '-');

/** Only the section under the heading whose slug is `anchor` (to the next heading of the same or higher level). */
export function section(src, anchor) {
  if (!anchor) return src;
  const lines = src.split('\n');
  let start = -1, level = 0, fence = false;
  for (let i = 0; i < lines.length; i++) {
    if (/^\s*```/.test(lines[i])) fence = !fence;
    if (fence) continue;
    const m = /^(#{1,6})\s+(.*)$/.exec(lines[i]);
    if (!m) continue;
    if (start < 0 && slug(m[2]) === anchor) { start = i; level = m[1].length; continue; }
    if (start >= 0 && m[1].length <= level) return lines.slice(start, i).join('\n');
  }
  return start >= 0 ? lines.slice(start).join('\n') : src;
}

function safeHref(href, base) {
  href = href.trim();
  if (href.startsWith('#')) return { href, local: true };
  try {
    const u = new URL(href, base || location.href);
    if (u.protocol === 'http:' || u.protocol === 'https:') return { href: u.href, local: false };
  } catch { /* ignore */ }
  return null;
}

function safeSrc(src, base) {
  try { const u = new URL(src.trim(), base || location.href); return u.protocol === 'http:' || u.protocol === 'https:' ? u.href : null; } catch { return null; }
}

/** Inline spans: `code`, **bold**, *em* / _em_, [text](href), ![alt](src). */
function inline(text, base) {
  const out = [];
  const re = /!\[([^\]]*)\]\(([^)\s]+)(?:\s+"[^"]*")?\)|(`+)([\s\S]*?)\3|\*\*([^*]+)\*\*|__([^_]+)__|\*([^*\s][^*]*?)\*|(?<![\w])_([^_\s][^_]*?)_(?![\w])|\[([^\]]+)\]\(([^)\s]+)(?:\s+"[^"]*")?\)/g;
  let last = 0, m;
  while ((m = re.exec(text))) {
    if (m.index > last) out.push(text.slice(last, m.index));
    if (m[2] != null && m[0][0] === '!') {
      const src = safeSrc(m[2], base);
      out.push(src ? h('img.md-img', { src, alt: m[1] || '', loading: 'lazy', decoding: 'async' }) : m[1]);
    }
    else if (m[3]) out.push(h('code', m[4]));
    else if (m[5] || m[6]) out.push(h('strong', inline(m[5] || m[6], base)));
    else if (m[7] || m[8]) out.push(h('em', inline(m[7] || m[8], base)));
    else if (m[9]) {
      const link = safeHref(m[10], base);
      out.push(link ? h('a', { href: link.href, ...(link.local ? {} : { target: '_blank', rel: 'noopener noreferrer' }) }, inline(m[9], base)) : m[9]);
    }
    last = re.lastIndex;
  }
  if (last < text.length) out.push(text.slice(last));
  return out;
}

const isTableSep = (l) => /^\s*\|?\s*:?-{2,}:?\s*(\|\s*:?-{2,}:?\s*)*\|?\s*$/.test(l);
const cells = (l) => l.trim().replace(/^\|/, '').replace(/\|$/, '').split('|').map(c => c.trim());

/** Render markdown `src` into a DocumentFragment-like array of nodes. `base` resolves relative links. */
export function renderMarkdown(src, { base } = {}) {
  const lines = String(src).replace(/\r\n?/g, '\n').split('\n');
  const out = [];
  let i = 0;
  while (i < lines.length) {
    const line = lines[i];
    if (!line.trim()) { i++; continue; }
    // fenced code
    const fence = /^\s*(```|~~~)\s*([\w+-]*)/.exec(line);
    if (fence) {
      const body = []; i++;
      while (i < lines.length && !lines[i].trim().startsWith(fence[1])) body.push(lines[i++]);
      i++;
      out.push(h('pre', h('code', { 'data-lang': fence[2] || null }, body.join('\n'))));
      continue;
    }
    // heading
    const hd = /^(#{1,6})\s+(.*?)\s*#*\s*$/.exec(line);
    if (hd) {
      const lv = Math.min(6, hd[1].length + 1); // doc h1 renders as h2 inside the page
      out.push(h('h' + lv, { id: 'doc-' + slug(hd[2]) }, inline(hd[2], base)));
      i++; continue;
    }
    // rule
    if (/^\s*([-*_])(\s*\1){2,}\s*$/.test(line)) { out.push(h('hr')); i++; continue; }
    // table
    if (line.includes('|') && i + 1 < lines.length && isTableSep(lines[i + 1])) {
      const head = cells(line); i += 2;
      const rows = [];
      while (i < lines.length && lines[i].includes('|') && lines[i].trim()) rows.push(cells(lines[i++]));
      out.push(h('div.md-table', h('table.table',
        h('thead', h('tr', head.map(c => h('th', inline(c, base))))),
        h('tbody', rows.map(r => h('tr', head.map((_, k) => h('td', inline(r[k] || '', base)))))))));
      continue;
    }
    // block quote
    if (/^\s*>/.test(line)) {
      const body = [];
      while (i < lines.length && /^\s*>/.test(lines[i])) body.push(lines[i++].replace(/^\s*>\s?/, ''));
      out.push(h('blockquote', renderMarkdown(body.join('\n'), { base })));
      continue;
    }
    // lists
    const li = /^(\s*)([-*+]|\d+[.)])\s+(.*)$/.exec(line);
    if (li) { const [node, next] = list(lines, i, li[1].length, base); out.push(node); i = next; continue; }
    // paragraph
    const para = [];
    while (i < lines.length && lines[i].trim() && !/^\s*(```|~~~|#{1,6}\s|>|([-*+]|\d+[.)])\s)/.test(lines[i]) &&
      !(lines[i].includes('|') && i + 1 < lines.length && isTableSep(lines[i + 1]))) para.push(lines[i++].trim());
    if (para.length) out.push(h('p', inline(para.join(' '), base)));
    else i++;
  }
  return out;
}

function list(lines, i, indent, base) {
  const ordered = /^\s*\d/.test(lines[i]);
  const el = h(ordered ? 'ol' : 'ul');
  while (i < lines.length) {
    const m = /^(\s*)([-*+]|\d+[.)])\s+(.*)$/.exec(lines[i]);
    if (!m || m[1].length < indent) break;
    if (m[1].length > indent) {
      const [sub, next] = list(lines, i, m[1].length, base);
      (el.lastChild || el).append(sub); i = next; continue;
    }
    const text = [m[3]]; i++;
    while (i < lines.length && lines[i].trim() && !/^\s*([-*+]|\d+[.)])\s+/.test(lines[i]) && /^\s{2,}/.test(lines[i])) text.push(lines[i++].trim());
    const task = /^\[( |x)\]\s+(.*)$/i.exec(text.join(' '));
    el.append(task ? h('li.task', h('span.task-box' + (task[1] !== ' ' ? '.on' : ''), { 'aria-hidden': 'true' }), inline(task[2], base)) : h('li', inline(text.join(' '), base)));
    while (i < lines.length && !lines[i].trim() && /^\s*([-*+]|\d+[.)])\s+/.test(lines[i + 1] || '') && (/^(\s*)/.exec(lines[i + 1])[1].length >= indent)) i++;
  }
  return [el, i];
}
