// =============================================================================
// js/hand_figure.js — HandMotion 的手部圖：L1~L6 / R1~R6 標籤 + 引線（新舊版共用）
// -----------------------------------------------------------------------------
// 圖：picture/hand_o6.png，由官方 URDF（github.com/linker-bot/linkerhand-urdf，
//     Apache-2.0）的 O6 左右手模型渲染：張開姿勢（6 個主動關節都是 0）、從手背看、
//     銀色材質；左手在左、右手在右，跟「目前刻度」表的順序一樣。
//     重新渲染：hurocup_interface/dev/手部圖渲染工具/（README 有步驟，compose.py 會印出新的 ANCHORS）。
// 關節點（ANCHORS）是同一次渲染算出來的投影位置（相對於圖的 %），
//     手指 = 第一節中間，拇指 1 = 拇指第一節（彎曲），拇指 2 = 拇指根部（橫擺）。
// 關節順序跟 js/hand_presets.js、HandControl 的滑桿一致：
//     1 拇指彎曲  2 拇指橫擺  3 食指  4 中指  5 無名指  6 小指
//
// 用法：<div class="hand-figure"><img class="hand-photo" src="picture/hand_o6.png"></div>
//       載入這支就會自動在每個 .hand-figure 裡加上標籤與引線。
// 只畫圖，不送任何指令。標籤是 span.hand-joint[data-j="L3"]，新版可以用它做連動。
// =============================================================================
(function () {
    'use strict';
    var NS = 'http://www.w3.org/2000/svg';

    var ANCHORS = {
        L1: [29.80, 79.15], L2: [20.96, 81.34], L3: [21.64, 34.60], L4: [15.72, 32.45], L5: [9.92, 34.60], L6: [4.30, 37.90],
        R1: [70.20, 79.15], R2: [79.04, 81.34], R3: [78.36, 34.60], R4: [84.28, 32.45], R5: [90.08, 34.60], R6: [95.70, 37.90],
    };
    var NAMES = ['拇指彎曲', '拇指橫擺', '食指', '中指', '無名指', '小指'];
    // 手指間距只有十幾 px，標籤上下錯開兩排；拇指的兩個放在圖下方
    var ROW = { 1: 'bottom', 2: 'bottom', 3: 'near', 4: 'far', 5: 'near', 6: 'far' };
    var TOP_FAR = 40, TOP_NEAR = 18, BOTTOM = 16;   // 標籤中心離圖上 / 下緣的距離（px）

    // 舊版沒有主題變數，用 fallback 顏色（跟舊版的青色系一致）
    var CSS =
        // 標籤在圖的上下方，空間留在 .hand-stage 的 margin（容器的 padding 頁面常用 inline 寫死）
        '.hand-figure{position:relative}' +
        '.hand-stage{position:relative;line-height:0;margin:' + (TOP_FAR + 12) + 'px 4px ' + (BOTTOM + 12) + 'px}' +
        '.hand-photo{display:block;width:100%;height:auto;user-select:none;-webkit-user-drag:none}' +
        '.hand-lines{position:absolute;left:0;top:0;width:100%;height:100%;overflow:visible;pointer-events:none}' +
        '.hand-lines line{stroke:var(--hand-line,#03e9f4);stroke-width:1.2;opacity:.7;transition:stroke-width .15s,opacity .2s}' +
        '.hand-lines circle{fill:var(--hand-line,#03e9f4);stroke:#fff;stroke-width:.8;transition:r .15s}' +
        '.hand-lines g.hl line{stroke-width:2.2;opacity:1}' +
        '.hand-lines g.hl circle{r:4}' +
        '.hand-joint{position:absolute;z-index:2;width:24px;height:17px;margin:-9px 0 0 -12px;' +
            'display:flex;align-items:center;justify-content:center;box-sizing:border-box;' +
            'font:700 10px/1 Consolas,Monaco,monospace;color:var(--hand-chip-fg,#fff);' +
            'background:var(--hand-chip-bg,#222);border:1px solid var(--hand-line,#03e9f4);border-radius:5px;' +
            'cursor:default;user-select:none;transition:background-color .15s,color .15s}' +
        '.hand-joint.hl{background:var(--hand-line,#03e9f4);color:var(--hand-chip-hl-fg,#050505)}';

    function line(svg, j) {
        var g = document.createElementNS(NS, 'g');
        g.setAttribute('data-j', j);
        g.appendChild(document.createElementNS(NS, 'line'));
        var c = document.createElementNS(NS, 'circle');
        c.setAttribute('r', '2.6');
        g.appendChild(c);
        svg.appendChild(g);
        return g;
    }

    function build(fig) {
        var img = fig.querySelector('img.hand-photo');
        if (!img || fig.querySelector('.hand-stage')) return;
        var stage = document.createElement('div');
        stage.className = 'hand-stage';
        img.parentNode.insertBefore(stage, img);
        stage.appendChild(img);
        var svg = document.createElementNS(NS, 'svg');
        svg.setAttribute('class', 'hand-lines');
        stage.appendChild(svg);

        var items = Object.keys(ANCHORS).map(function (j) {
            var n = +j.charAt(1);
            var chip = document.createElement('span');
            chip.className = 'hand-joint';
            chip.setAttribute('data-j', j);
            chip.textContent = j;
            chip.title = j + '　' + NAMES[n - 1];
            stage.appendChild(chip);
            return { j: j, row: ROW[n], chip: chip, g: line(svg, j) };
        });

        function layout() {
            var W = stage.clientWidth, H = stage.clientHeight;
            if (!W || !H) return;
            items.forEach(function (it) {
                var a = ANCHORS[it.j], ax = a[0] / 100 * W, ay = a[1] / 100 * H;
                var ly = it.row === 'far' ? -TOP_FAR : it.row === 'near' ? -TOP_NEAR : H + BOTTOM;
                it.chip.style.left = ax + 'px';
                it.chip.style.top = ly + 'px';
                var ln = it.g.firstChild, c = it.g.lastChild;
                ln.setAttribute('x1', ax); ln.setAttribute('y1', ly + (ly < 0 ? 8 : -8));
                ln.setAttribute('x2', ax); ln.setAttribute('y2', ay);
                c.setAttribute('cx', ax); c.setAttribute('cy', ay);
            });
        }
        // 滑過標籤：引線變粗（純畫面）
        items.forEach(function (it) {
            it.chip.addEventListener('mouseenter', function () { it.chip.classList.add('hl'); it.g.classList.add('hl'); });
            it.chip.addEventListener('mouseleave', function () { it.chip.classList.remove('hl'); it.g.classList.remove('hl'); });
        });
        if (img.complete) layout(); else img.addEventListener('load', layout);
        if (window.ResizeObserver) new ResizeObserver(layout).observe(stage);
        else window.addEventListener('resize', layout);
    }

    function init() {
        var st = document.createElement('style');
        st.id = 'hand-figure-style';
        st.textContent = CSS;
        document.head.insertBefore(st, document.head.firstChild);   // 放最前面，頁面自己的 CSS 可以蓋過
        document.querySelectorAll('.hand-figure').forEach(build);
    }
    window.HAND_FIGURE = { anchors: ANCHORS, names: NAMES };

    if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', init);
    else init();
})();
