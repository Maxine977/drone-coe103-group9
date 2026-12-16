'use strict';

// Keep the XY trace for this session independently of the rolling plots.
class TraceBuffer {
    end = null;
    rows = new Map();
    track = [];
    addPosition({x_m:x, y_m:y}) {
        if (!Number.isFinite(x) || !Number.isFinite(y)) return;
        const last = this.track.at(-1);
        if (last && x === last[0] && y === last[1]) return;
        this.track.push([x,y]);
        // Bound SVG work on long runs. Thin only the older half, keeping
        // the start, the full time span and all recent positions.
        if (this.track.length > 8192) {
            this.track = this.track.filter((_,i) => i >= 4096 || i % 2 === 0);
        }
    }
    add(batch) {
        for (const row of batch) {
            if (row.name === 'navigation') this.addPosition(row.values);
            const t = this.end == null ? row.sample_ms : this.end + ((row.sample_ms - this.end) | 0);
            this.end = Math.max(this.end ?? t, t);
            if (!this.rows.has(row.name)) this.rows.set(row.name, []);
            const list = this.rows.get(row.name);
            const sample = {t, values:row.values};
            if (!list.length || t > list.at(-1).t) list.push(sample);
            else {
                const i = lowerBound(list, t);
                list.splice(i, Number(list[i]?.t === t), sample);
            }
        }
        for (const list of this.rows.values()) {
            const drop = lowerBound(list, this.end - 60000);
            if (drop) list.splice(0, drop);
        }
    }
    copy() {
        const snapshot = new TraceBuffer();
        snapshot.end = this.end;
        snapshot.track = this.track.slice();
        for (const [key, rows] of this.rows) snapshot.rows.set(key, rows.slice());
        return snapshot;
    }
    window(group, span) {
        const rows = this.rows.get(group) || [];
        return rows.slice(lowerBound(rows, this.end - span));
    }
}

function lowerBound(rows, time) {
    let lo = 0, hi = rows.length;
    while (lo < hi) {
        const mid = (lo + hi) >> 1;
        if (rows[mid].t < time) lo = mid + 1;
        else hi = mid;
    }
    return lo;
}

function attrs(node, values) {
    for (const [key, value] of Object.entries(values)) {
        if (node.getAttribute(key) !== String(value)) node.setAttribute(key, value);
    }
    return node;
}
function svgNode(parent, tag, values = {}) {
    const node = document.createElementNS('http://www.w3.org/2000/svg', tag);
    parent.append(node);
    return attrs(node, values);
}
function text(node, value) {
    if (node.textContent !== String(value)) node.textContent = value;
}

// A gap in a slow polling schedule is different from a gap at 500 Hz.
function gapLimit(group, rows) {
    if (group.startsWith('scope_')) return 5;
    const steps = [];
    for (let i = Math.max(1, rows.length - 64); i < rows.length; i++) {
        steps.push(rows[i].t - rows[i-1].t);
    }
    steps.sort((a,b) => a-b);
    return Math.max(32, Math.min(3500, 3 * (steps[steps.length >> 1] || 250)));
}

// Emit each occupied pixel's first, min, max and last sample in time order.
// Never bridge a missing value or a long silence with an invented straight line.
function tracePath({rows, field, gap}, x, y) {
    let d = '', prev = -Infinity, col = -1, first, last, low, high, join = false;
    function flush() {
        if (!first) return;
        const pair = low.t < high.t ? [low, high] : [high, low];
        let prior;
        for (const pt of [first, ...pair, last]) {
            if (pt === prior) continue;
            d += `${join ? 'L' : 'M'}${x(pt.t).toFixed(2)} ${y(pt.values[field]).toFixed(2)}`;
            prior = pt;
            join = true;
        }
        first = null;
    }
    for (const row of rows) {
        const v = row.values[field], px = Math.floor(x(row.t));
        if (!Number.isFinite(v) || row.t - prev > gap) {
            flush(); join = false;
            if (!Number.isFinite(v)) continue;
        }
        if (px !== col) flush();
        if (!first) first = low = high = row;
        if (v < low.values[field]) low = row;
        if (v > high.values[field]) high = row;
        col = px; last = row; prev = row.t;
    }
    flush();
    return d.replace(/M([^ML]+)(?=M|$)/g, 'M$1h0.1');
}

class TracePlot {
    constructor(el, legend) {
        this.el = el;
        this.legend = legend;
        this.svg = svgNode(el, 'svg', {'aria-hidden':true});
        this.ticks = Array.from({length:5}, () => ({
            grid: svgNode(this.svg, 'line', {stroke:'var(--grid)'}),
            y: svgNode(this.svg, 'text', {'text-anchor':'end'}),
            x: svgNode(this.svg, 'text')
        }));
        this.lines = svgNode(this.svg, 'g', {fill:'none', 'stroke-linecap':'round', 'stroke-linejoin':'round'});
        this.empty = svgNode(this.svg, 'text', {'text-anchor':'middle'});
        this.cursor = svgNode(this.svg, 'line', {stroke:'var(--muted)', visibility:'hidden'});
        this.tip = document.createElement('div');
        this.tip.className = 'chart-tip';
        this.tip.hidden = true;
        el.append(this.tip);
        el.onpointermove = e => this.inspect(e.clientX - el.getBoundingClientRect().left);
        el.onpointerdown = el.onpointermove;
        el.onpointerleave = () => this.inspect(null);
    }
    // Expand immediately; wait for a persistently smaller range before zooming in.
    scale(min, max) {
        if (this.range && min >= this.range[0] && max <= this.range[1]) {
            if (max-min > (this.range[1]-this.range[0])*.35) this.shrink = null;
            else this.shrink ??= performance.now();
            if (!this.shrink || performance.now()-this.shrink < 4000) return;
        }
        const span = Math.max(max-min, .01);
        const base = 10 ** Math.floor(Math.log10(span / 4));
        const step = [1,2,2.5,5,10,20].find(v => v*base >= span*.32) * base;
        const center = Math.round((min+max)/2/step)*step;
        this.range = [center-2*step, center+2*step];
        if (min < this.range[0] || max > this.range[1]) this.range = [center-4*step, center+4*step];
        this.shrink = null;
    }
    draw(buf, span, spec) {
        const w = this.el.clientWidth, h = this.el.clientHeight;
        if (!w || !h) return;
        const key = spec.map(s => s.group + '.' + s.field).join(',');
        if (key !== this.key || this.buf !== buf) this.range = null;
        if (this.key === key && this.buf === buf && this.end === buf.end && this.span === span && this.w === w && this.h === h) return;
        Object.assign(this, {buf, end:buf.end, span, w, h});
        if (this.key !== key) {
            this.key = key;
            this.lines.replaceChildren();
            this.legend.replaceChildren();
            for (const {name} of spec) {
                svgNode(this.lines, 'path');
                const label = document.createElement('span');
                label.textContent = name;
                this.legend.append(label);
            }
        }
        const groups = new Map();
        let min = Infinity, max = -Infinity;
        this.data = spec.map(s => {
            if (!groups.has(s.group)) {
                const rows = buf.window(s.group, span);
                groups.set(s.group, {rows, gap:gapLimit(s.group, rows)});
            }
            const data = groups.get(s.group);
            for (const row of data.rows) {
                const v = row.values[s.field];
                if (Number.isFinite(v)) { min = Math.min(min,v); max = Math.max(max,v); }
            }
            return {...s, ...data};
        });
        if (Number.isFinite(min)) this.scale(min,max);
        const [lo, hi] = this.range || [-1,1];
        const left = 58, right = w-12, bottom = h-28, top = 14;
        const x = t => right + (t-buf.end)/span*(right-left);
        const y = v => bottom - (v-lo)/(hi-lo)*(bottom-top);
        Object.assign(this, {left, right});
        const digits = Math.max(0, Math.ceil(-Math.log10((hi-lo)/4)) + 1);
        this.ticks.forEach((tick,i) => {
            const v = lo + (hi-lo)*i/4, t = (i-4)*span/4;
            attrs(tick.grid,{x1:left,x2:right,y1:y(v),y2:y(v)});
            attrs(tick.y,{x:left-9,y:y(v)+4});
            text(tick.y, Number(v.toFixed(digits)));
            attrs(tick.x,{x:x(buf.end+t),y:h-6,'text-anchor':i===4?'end':i?'middle':'start'});
            text(tick.x, w < 370 && i%2 ? '' : `${t/1000} s`);
        });
        this.data.forEach((s,i) => attrs(this.lines.children[i], {d:tracePath(s,x,y)}));
        attrs(this.empty,{x:(left+right)/2,y:h/2-17});
        text(this.empty, Number.isFinite(min) ? '' : '时间窗内暂无有效样本');
        this.inspect(this.px);
    }
    inspect(px) {
        this.px = px;
        const show = px != null && px >= this.left && px <= this.right;
        this.tip.hidden = !show;
        if (!show) { attrs(this.cursor,{visibility:'hidden'}); return; }
        attrs(this.cursor,{visibility:'visible',x1:px,x2:px,y1:14,y2:this.h-28});
        const at = this.end - this.span*(this.right-px)/(this.right-this.left);
        const lines = [`${((at-this.end)/1000).toFixed(3)} s`];
        for (const {rows, gap, field, name} of this.data) {
            const i = lowerBound(rows,at), a = rows[i-1], b = rows[i];
            const near = !a || (b && b.t-at < at-a.t) ? b : a;
            const value = near && Math.abs(near.t-at) <= gap/2 ? near.values[field] : null;
            lines.push(`${name}   ${value ?? '—'}`);
        }
        text(this.tip,lines.join('\n'));
        this.tip.style.left = `${Math.max(0,px > this.w/2 ? px-this.tip.offsetWidth-10 : px+10)}px`;
    }
}
