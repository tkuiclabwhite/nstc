// =============================================================================
// js/motor_spec.js — 全身馬達型號與刻度換算（單一來源）
// -----------------------------------------------------------------------------
// 換馬達時只改這個檔案的 MODEL_OF_ID。介面上的換算計算機、條狀圖、MotorMonitor
// 都從這裡取規格。
//
// 目前配置（2026-11 新機）：
//   ID  1–14  雙手      XM540-W270
//   ID 15     腰        XM540-W270
//   ID 16/19/22/25      H54-100-S500-R（舊 PRO）
//   ID 17/18/20/21/23/24/26/27  H42-20-S300-R（舊 PRO）
//   ID 28–30  頭部      XM430-W210
//
// 規格（ROBOTIS e-Manual）：
//   X 系列（XM540 / XM430 相同）：一圈 4096 刻度，0 ~ 4095，中心 2048
//                                  速度單位 0.229 rpm
//   H54-100-S500-R：一圈 501923 刻度，−250961 ~ +250961，中心 0
//                   速度單位 0.00199234 rpm
//   H42-20-S300-R ：一圈 303750 刻度，−151875 ~ +151875，中心 0
//                   速度單位 0.00329218 rpm
//
// 從大人型 ros2_adult 帶過來，規格相同；nstc 實際只接雙手 1–14 和頭部 28–30（都是 X 系列）。
// ⚠ 這份只影響網頁顯示與換算。後端另外寫死的地方：
//   - src/drivers/motor_control/motor_control/driver_node.py：is_p_series（16–27，已同步）
//   - src/motionpackage/motionpackage/motionpackage.py：_special_undo_speeds（undo 速度，已同步）
// =============================================================================
(function () {
    'use strict';

    var MODELS = {
        XM540: { key: 'XM540', name: 'XM540-W270',     series: 'X',   ticksPerRev: 4096,   center: 2048, min: 0,       max: 4095,   rpmPerUnit: 0.229 },
        XM430: { key: 'XM430', name: 'XM430-W210',     series: 'X',   ticksPerRev: 4096,   center: 2048, min: 0,       max: 4095,   rpmPerUnit: 0.229 },
        H54:   { key: 'H54',   name: 'H54-100-S500-R', series: 'PRO', ticksPerRev: 501923, center: 0,    min: -250961, max: 250961, rpmPerUnit: 0.00199234 },
        H42:   { key: 'H42',   name: 'H42-20-S300-R',  series: 'PRO', ticksPerRev: 303750, center: 0,    min: -151875, max: 151875, rpmPerUnit: 0.00329218 },
    };

    var MODEL_OF_ID = {};
    var i;
    for (i = 1; i <= 15; i++) MODEL_OF_ID[i] = 'XM540';
    [16, 19, 22, 25].forEach(function (id) { MODEL_OF_ID[id] = 'H54'; });
    [17, 18, 20, 21, 23, 24, 26, 27].forEach(function (id) { MODEL_OF_ID[id] = 'H42'; });
    for (i = 28; i <= 30; i++) MODEL_OF_ID[i] = 'XM430';

    function model(id) { return MODELS[MODEL_OF_ID[id]] || MODELS.XM540; }
    function isPro(id) { return model(id).series === 'PRO'; }
    function idsOf(key) {
        return Object.keys(MODEL_OF_ID).map(Number).filter(function (id) { return MODEL_OF_ID[id] === key; });
    }

    // 刻度 ↔ 角度（相對中心，度）
    function toDeg(id, ticks) { var m = model(id); return (ticks - m.center) * 360 / m.ticksPerRev; }
    function fromDeg(id, deg) { var m = model(id); return Math.round(m.center + deg * m.ticksPerRev / 360); }
    // 速度單位 ↔ rpm
    function toRpm(id, v) { return v * model(id).rpmPerUnit; }

    // X 系列數值換成某型號的等效數值（計算機用；位置是「相對量」，不含中心偏移）
    function posFactor(key) { return MODELS[key].ticksPerRev / MODELS.XM540.ticksPerRev; }
    function speedFactor(key) { return MODELS.XM540.rpmPerUnit / MODELS[key].rpmPerUnit; }

    window.MOTOR_SPEC = {
        MODELS: MODELS,
        MODEL_OF_ID: MODEL_OF_ID,
        PRO_IDS: idsOf('H54').concat(idsOf('H42')).sort(function (a, b) { return a - b; }),
        idsOf: idsOf,
        model: model,
        isPro: isPro,
        toDeg: toDeg,
        fromDeg: fromDeg,
        toRpm: toRpm,
        posFactor: posFactor,
        speedFactor: speedFactor,
    };
})();
