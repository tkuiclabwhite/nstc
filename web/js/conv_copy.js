// =============================================================================
// js/conv_copy.js — 馬達刻度換算表：每一格加「複製」小圖示（新舊版共用）
// -----------------------------------------------------------------------------
// 換算表（.conv-table）的六個輸入框：點格子本身會觸發換算（原本的 onclick），
// 所以不能用「點格子就複製」。這支在每格右側加一顆小按鈕：
//   - 滑鼠移到格子上、或游標在格子裡時才出現（觸控螢幕一直顯示）
//   - 點下去複製那一格的數字，圖示原地變成 ✓ 約 1 秒
// 不改任何既有程式與 onclick；樣式自己注入，舊版沒有 design_common 也能用，
// 新版的顏色跟著 --accent / --text-muted 等 token 走。
//
// 剪貼簿：navigator.clipboard 只在 https / localhost 可用，
// 從別台電腦用 http://機器人IP 開頁面會失敗 → 改用隱藏 textarea + execCommand('copy')。
// =============================================================================
(function () {
    'use strict';

    var ICON_COPY = '<svg viewBox="0 0 16 16" width="12" height="12" aria-hidden="true">' +
        '<rect x="5" y="5" width="8.5" height="8.5" rx="1.8" fill="none" stroke="currentColor" stroke-width="1.6"/>' +
        '<path d="M10.5 3.2V3a1.5 1.5 0 0 0-1.5-1.5H3A1.5 1.5 0 0 0 1.5 3v6A1.5 1.5 0 0 0 3 10.5h.2" fill="none" stroke="currentColor" stroke-width="1.6" stroke-linecap="round"/></svg>';
    var ICON_DONE = '<svg viewBox="0 0 16 16" width="12" height="12" aria-hidden="true">' +
        '<path d="M3 8.5l3.2 3.2L13 4.8" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round"/></svg>';

    var CSS = [
        '.conv-table td.cc-cell { position: relative; }',
        // 右邊固定留出圖示的位置，出現時才不會蓋住數字
        '.conv-table td.cc-cell input { display: block; margin: 0; padding-left: 3px !important; padding-right: 21px !important; }',   // block：去掉行內元素底下的空隙，圖示才會對準輸入框正中
        '.conv-copy {',
        // 垂直置中用 top/bottom + margin:auto，不用 transform：新版所有按鈕 hover 會上浮 1px（motion.css），
        // 那條規則會蓋掉 transform，圖示就往下掉半格；這裡也直接鎖住 transform
        '  position: absolute; top: 0; bottom: 0; right: 5px; margin: auto 0; transform: none !important;',
        '  display: flex; align-items: center; justify-content: center;',
        '  width: 16px; height: 16px; padding: 0; border: 0; border-radius: 5px;',
        '  background: var(--surface-3, #e8e8ec); color: var(--text-muted, #555);',
        '  cursor: pointer; opacity: 0; pointer-events: none;',
        '  transition: opacity 140ms ease, background-color 140ms ease, color 140ms ease;',
        '}',
        '.conv-table td.cc-cell:hover .conv-copy,',
        '.conv-table td.cc-cell:focus-within .conv-copy,',
        '.conv-copy.done { opacity: 1; pointer-events: auto; }',
        '.conv-copy:hover { background: var(--accent, #2563eb); color: var(--accent-fg, #fff); }',
        '.conv-copy.done { background: var(--on, #16a34a); color: #fff; }',
        '.conv-copy:focus-visible { outline: 2px solid var(--accent, #2563eb); outline-offset: 1px; }',
        '@media (hover: none) { .conv-copy { opacity: .85; pointer-events: auto; } }',
        '@media (prefers-reduced-motion: no-preference) {',
        '  .conv-copy.done svg { animation: cc-pop 260ms cubic-bezier(.34, 1.56, .64, 1); }',
        '}',
        '@keyframes cc-pop { from { transform: scale(.4); } to { transform: scale(1); } }',
    ].join('\n');

    function copyText(text, done) {
        function fallback() {
            var ta = document.createElement('textarea');
            ta.value = text;
            ta.setAttribute('readonly', '');
            ta.style.cssText = 'position:fixed; top:0; left:0; opacity:0; pointer-events:none;';
            document.body.appendChild(ta);
            ta.select();
            var ok = false;
            try { ok = document.execCommand('copy'); } catch (e) { /* ignore */ }
            document.body.removeChild(ta);
            done(ok);
        }
        if (navigator.clipboard && window.isSecureContext) {
            navigator.clipboard.writeText(text).then(function () { done(true); }, fallback);
        } else {
            fallback();
        }
    }

    function attach(input) {
        var td = input.parentNode;
        if (!td || td.querySelector('.conv-copy')) return;
        td.classList.add('cc-cell');
        var b = document.createElement('button');
        b.type = 'button';                    // 頁面包在 <form> 裡，避免 submit
        b.className = 'conv-copy';
        b.title = '複製這格的數字';
        b.setAttribute('aria-label', '複製 ' + input.id);
        b.innerHTML = ICON_COPY;
        // 不搶輸入框的焦點，也不觸發格子本身的換算
        b.addEventListener('mousedown', function (e) { e.preventDefault(); });
        b.addEventListener('click', function (e) {
            e.preventDefault();
            e.stopPropagation();
            copyText(String(input.value).trim(), function (ok) {
                if (!ok) { b.title = '複製失敗'; return; }
                b.innerHTML = ICON_DONE;
                b.classList.add('done');
                clearTimeout(b._t);
                b._t = setTimeout(function () {
                    b.innerHTML = ICON_COPY;
                    b.classList.remove('done');
                }, 1000);
            });
        });
        td.appendChild(b);
    }

    function init() {
        var st = document.createElement('style');
        st.id = 'conv-copy-style';
        st.textContent = CSS;
        document.head.appendChild(st);
        var list = document.querySelectorAll('.conv-table input[type=text]');
        for (var i = 0; i < list.length; i++) attach(list[i]);
    }

    if (document.readyState === 'loading') document.addEventListener('DOMContentLoaded', init);
    else init();
})();
