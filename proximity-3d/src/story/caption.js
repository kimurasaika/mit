// story/caption.js - the story caption: main line, sub line, small line, each followed by its tag
// chips ([SIM] proxsim, [MODEL] JOS-3, [FW] firmware, [HUB] hub text, [CITED] external source,
// [CONCEPT] designed not built, [ILLUS] illustration only). hud.setCaption escapes HTML and has
// no tags, so the story uses its own element. Pure render of {main, sub, small, tags...} + opacity.

export const TAGS = ['SIM', 'MODEL', 'FW', 'HUB', 'CITED', 'CONCEPT', 'ILLUS'];

export const esc = (s) => String(s == null ? '' : s).replace(/[&<>"]/g, (c) => ({ '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;' }[c]));

/** HTML of tag chips for a list like ['MODEL', 'FW'] (unknown tags are dropped) */
export function tagChips(tags) {
  return (tags || []).filter((t) => TAGS.includes(t)).map((t) => `<i class="sty-tag ${t}">${t}</i>`).join('');
}

/** stable key of a caption: the fade-in restarts only when the main line changes (a sub line that
 *  appears later, e.g. at an event, does not re-fade the main line); c.key overrides */
export function capKey(c) {
  if (!c) return '';
  if (c.key != null) return String(c.key);
  return String(c.main || c.sub || c.small || '');
}

export class StoryCaption {
  constructor(parent) {
    this.el = document.createElement('div');
    this.el.className = 'sty-cap';
    parent.appendChild(this.el);
    this._html = '';
    this._o = '';
  }

  /** c = { main, tags, sub, subTags, small, smallTags, small2, small2Tags, quote } | null */
  set(c, opacity = 1) {
    const html = !c || (!c.main && !c.sub && !c.small) ? '' : [
      c.main ? `<span class="m">${esc(c.main)}${tagChips(c.tags)}</span>` : '',
      c.sub ? `<span class="s">${esc(c.sub)}${tagChips(c.subTags)}</span>` : '',
      c.small ? `<span class="x">${esc(c.small)}${tagChips(c.smallTags)}</span>` : '',
      c.small2 ? `<span class="x">${esc(c.small2)}${tagChips(c.small2Tags)}</span>` : '',
    ].join('');
    if (html !== this._html) {
      this._html = html;
      this.el.innerHTML = html;
      this.el.classList.toggle('quote', !!(c && c.quote));
      this.el.style.display = html ? '' : 'none';
    }
    const o = html ? Math.max(0, Math.min(1, opacity)).toFixed(3) : '0';
    if (o !== this._o) { this._o = o; this.el.style.opacity = o; }
  }

  text() { return this.el.textContent; }
}
