// =============================================================================
// js/robot_callouts.js — 人形圖的馬達標籤引線 + 可點的關節 + 聚光燈
// -----------------------------------------------------------------------------
// 馬達標籤（.pos-motor-btn）放在機器人旁邊，用一條線指到真正的關節位置。
// 關節位置寫在每顆標籤的 data-anchor="x,y"（關節中心，相對於圖的 %）。
// 沒有 data-anchor 的標籤不處理。
//
// 1. 引線：扭力關 → 紅（var(--off)）、扭力開 → 綠（var(--on)）
// 2. 關節點也能按：點關節 = 點旁邊的標籤（觸發同一個 onclick），
//    滑過關節 = 滑過標籤（motor-table.js 的提示框、右側表格連動照常）
// 3. 聚光燈（容器加 data-spotlight 才開，新版用）：
//    滑過標籤 / 關節 / 右側表格那一列 / 部位按鈕時，整張圖變暗，
//    那幾顆馬達周圍「局部變透明」：該區域換成透視圖（data-xray 指定的圖），
//    露出外殼裡面的馬達，邊緣柔和淡出，並加上馬達形狀的描邊。
//    範圍與描邊來自 js/motor_masks.js（window.MOTOR_MASKS），透視圖與人形圖是同一個鏡頭輸出的；
//    沒載入的話只有變暗 + 線變粗。
//
// 只讀取標籤的位置與 class，點擊時呼叫標籤原本的 onclick，不另外送指令。
// 調整位置用 dev/人形圖座標工具.html。
// =============================================================================
(function () {
    'use strict';
    var NS = 'http://www.w3.org/2000/svg';

    var CSS =
        '.callout-lines{position:absolute;left:0;top:0;width:100%;height:100%;pointer-events:none;overflow:visible}' +
        '.callout line{stroke:var(--off,#ff4d4d);stroke-width:1.4;stroke-linecap:round;opacity:.75;transition:stroke .3s,stroke-width .15s,opacity .25s}' +
        '.callout .cj{fill:var(--off,#ff4d4d);stroke:#fff;stroke-width:1;transition:fill .3s,r .15s}' +
        '.callout.on line{stroke:var(--on,#00d600)}' +
        '.callout.on .cj{fill:var(--on,#00d600)}' +
        '.callout.hl line{stroke-width:2.6;opacity:1}' +
        '.callout.hl .cj{r:5}' +
        // 關節的點擊範圍（透明，比畫出來的點大）
        '.callout-joint{position:absolute;width:22px;height:22px;margin:-11px 0 0 -11px;border-radius:50%;cursor:pointer;z-index:4}' +
        // 聚光燈
        '.callout-dim{fill:rgba(8,8,14,.42);opacity:0;transition:opacity .3s ease}' +
        '.spot-on .callout-dim{opacity:1}' +
        '.spot-on .callout:not(.hl) line{opacity:.18}' +
        // 局部透視：外層負責淡入與描邊的發光，內層兩片各自用遮罩
        '.callout-shape{position:absolute;pointer-events:none;opacity:0;transform:scale(.97);' +
            'transition:opacity .3s ease,transform .4s cubic-bezier(.34,1.56,.64,1)}' +
        '.callout-shape.show{opacity:1;transform:none}' +
        '.callout-shape>i{position:absolute;inset:0;-webkit-mask-size:100% 100%;mask-size:100% 100%;' +
            '-webkit-mask-repeat:no-repeat;mask-repeat:no-repeat}' +
        '.callout-shape .cs-xray{background-repeat:no-repeat}' +
        '.callout-shape .cs-line{background:var(--accent,#03e9f4);' +
            'filter:drop-shadow(0 0 2px var(--accent,#03e9f4)) drop-shadow(0 0 5px var(--accent,#03e9f4))}' +
        '@media (prefers-reduced-motion:no-preference){' +
        '.callout-shape.show .cs-line{animation:callout-breathe 1.6s ease-in-out infinite alternate}' +
        '@keyframes callout-breathe{from{opacity:.65}to{opacity:1}}' +
        '}' +
        '[data-perf="on"] .callout-shape .cs-line{animation:none!important}';

    function el(tag, attrs, parent) {
        var e = document.createElementNS(NS, tag);
        Object.keys(attrs || {}).forEach(function (k) { e.setAttribute(k, attrs[k]); });
        if (parent) parent.appendChild(e);
        return e;
    }

    function setup(box) {
        var btns = [].slice.call(box.querySelectorAll('.pos-motor-btn[data-anchor]'));
        if (!btns.length) return;
        var spotlight = box.hasAttribute('data-spotlight');
        var masks = spotlight ? (window.MOTOR_MASKS || {}) : {};
        var xray = box.dataset.xray || '';

        var svg = el('svg', { 'class': 'callout-lines', 'aria-hidden': 'true' });
        // 放在第一顆標籤前面：疊在圖上、在標籤的下面
        box.insertBefore(svg, btns[0]);

        if (spotlight) el('rect', { 'class': 'callout-dim', x: 0, y: 0, width: '100%', height: '100%' }, svg);

        var hover = null;   // 滑鼠在哪一顆的關節上

        // 一顆馬達的局部透視：放在線（svg）上面、標籤下面
        function makeShape(m) {
            if (!xray) return null;
            var s = document.createElement('div');
            s.className = 'callout-shape';
            s.style.left = m.x + '%'; s.style.top = m.y + '%';
            s.style.width = m.w + '%'; s.style.height = m.h + '%';
            var img = document.createElement('i'); img.className = 'cs-xray';
            var line = document.createElement('i'); line.className = 'cs-line';
            img.style.webkitMaskImage = img.style.maskImage = 'url("' + m.reveal + '")';
            line.style.webkitMaskImage = line.style.maskImage = 'url("' + m.outline + '")';
            // 透視圖對齊：這一小塊顯示整張透視圖裡對應的位置
            img.style.backgroundImage = 'url("' + xray + '")';
            img.style.backgroundSize = (10000 / m.w) + '% ' + (10000 / m.h) + '%';
            img.style.backgroundPosition = (m.w < 100 ? m.x / (100 - m.w) * 100 : 0) + '% ' +
                                           (m.h < 100 ? m.y / (100 - m.h) * 100 : 0) + '%';
            s.appendChild(img); s.appendChild(line);
            box.insertBefore(s, btns[0]);
            return s;
        }

        var items = btns.map(function (b) {
            var g = el('g', { 'class': 'callout' }, svg);
            var id = (b.id.match(/\d+$/) || [])[0];
            var it = {
                b: b, g: g,
                line: el('line', {}, g),
                dot: el('circle', { 'class': 'cj', r: 3 }, g),
                shape: masks[id] ? makeShape(masks[id]) : null,
                hit: document.createElement('div'),
            };
            // 關節的點擊範圍：點 / 滑過都轉給標籤
            it.hit.className = 'callout-joint';
            it.hit.title = '';
            box.insertBefore(it.hit, btns[0]);
            it.hit.addEventListener('click', function () { b.click(); });
            it.hit.addEventListener('mouseenter', function () {
                hover = it;
                b.dispatchEvent(new MouseEvent('mouseenter'));
                state();
            });
            it.hit.addEventListener('mouseleave', function () {
                hover = null;
                b.dispatchEvent(new MouseEvent('mouseleave'));
                state();
            });
            b.addEventListener('mouseenter', state);
            b.addEventListener('mouseleave', state);
            return it;
        });

        function layout() {
            var W = box.clientWidth, H = box.clientHeight;
            if (!W || !H) return;
            svg.setAttribute('viewBox', '0 0 ' + W + ' ' + H);
            items.forEach(function (it) {
                var a = it.b.dataset.anchor.split(',').map(Number);
                var ax = a[0] * W / 100, ay = a[1] * H / 100;
                var r = it.b.offsetWidth / 2;
                var cx = it.b.offsetLeft + r, cy = it.b.offsetTop + it.b.offsetHeight / 2;
                var dx = ax - cx, dy = ay - cy, d = Math.sqrt(dx * dx + dy * dy) || 1;
                // 線從標籤的邊緣出發，不穿過數字
                it.line.setAttribute('x1', cx + dx / d * r);
                it.line.setAttribute('y1', cy + dy / d * r);
                it.line.setAttribute('x2', ax);
                it.line.setAttribute('y2', ay);
                it.dot.setAttribute('cx', ax);
                it.dot.setAttribute('cy', ay);
                it.hit.style.left = a[0] + '%';
                it.hit.style.top = a[1] + '%';
            });
        }

        function state() {
            var any = false;
            items.forEach(function (it) {
                var c = it.b.classList;
                var hl = it === hover || c.contains('m-link') || it.b.matches(':hover');
                any = any || hl;
                var cls = 'callout' + (c.contains('torque-on') ? ' on' : '') + (hl ? ' hl' : '');
                if (it.g.getAttribute('class') !== cls) it.g.setAttribute('class', cls);
                // 只在有變化時才改，否則會觸發下面的 MutationObserver 形成迴圈
                if (it.shape && it.shape.classList.contains('show') !== hl) it.shape.classList.toggle('show', hl);
            });
            if (spotlight && svg.classList.contains('spot-on') !== any) svg.classList.toggle('spot-on', any);
        }

        layout();
        state();
        new MutationObserver(state).observe(box, { subtree: true, attributes: true, attributeFilter: ['class'] });
        window.addEventListener('resize', layout);
        window.addEventListener('load', layout);
        // 圖片載入前容器可能還沒有高度
        var img = box.querySelector('img');
        if (img && !img.complete) img.addEventListener('load', layout);
    }

    function init() {
        var style = document.createElement('style');
        style.textContent = CSS;
        document.head.appendChild(style);
        document.querySelectorAll('.robot-overlay-container').forEach(setup);
    }

    if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', init);
    else init();
})();
