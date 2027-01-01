% SFRA_SELFTEST 无硬件离线自检脚本：在 MATLAB 中精确仿真 F28335 单精度 SFRA 内核与协议编解码。
%
% 验证内容:
%   Test 1: 50 kHz 离散一阶低通对象 (fc ~ 500 Hz)，验证增量旋转 + 6 位科学计数法幅相精度 (< 0.1 dB / < 0.5 deg)
%   Test 2: 叠加 311 V 50 Hz 强基波与 15 V 150 Hz 三次谐波，验证 20 ms 整周期对齐下的正交抑制能力
%   Test 3: 模拟含右半平面零点 (RHPZ) 的二阶开环环路增益，验证 fc / PM / GM 提取与英文 Bode 叠图
%
% 用法:
%   在 MATLAB 中直接运行 sfra_selftest（无需连接硬件、无需 Control System Toolbox）。

clear; clc; close all;

fprintf('============================================================\n');
fprintf('Running Offline SFRA Self-Test (Simulating F28335 single)\n');
fprintf('============================================================\n');

%% -------------------- Test 1: 50 kHz 离散一阶低通自环 --------------------
cfg1 = sfra_presets('default');
cfg1.presetName   = 'self_lpf';
cfg1.titleEn      = 'Self-Test First-Order LPF (fs = 50 kHz)';
cfg1.measureType  = 'plant';
cfg1.fs           = 50000;
cfg1.fStart       = 10;
cfg1.fStop        = 10000;
cfg1.ptsPerDec    = 12;
cfg1.amp          = 0.5;
cfg1.settleCycles = 10;
cfg1.measCycles   = 20;
cfg1.minMeasSec   = 0.06;
cfg1.maxMeasSec   = 1.00;
plan1 = sfra_plan_freqs(cfg1);

aLpf = 0.0609;  % y[n] = (1 - a)*y[n-1] + a*x[n], fc ~ 500 Hz @ 50 kHz
raw1 = run_dsp_sim_sweep(plan1, @(x, st) step_lpf(x, st, aLpf), 0);
res1 = sfra_postprocess(plan1, raw1, cfg1);

% 解析离散频率响应 H(e^{jw}) = a / (1 - (1 - a)*e^{-jw})
zInv1 = exp(-1i * 2 * pi * plan1.freq_Hz / cfg1.fs);
Htrue1 = aLpf ./ (1 - (1 - aLpf) * zInv1);
magTrue1 = 20 * log10(abs(Htrue1));
phTrue1  = unwrap(angle(Htrue1)) * (180 / pi);

errMag1 = max(abs(res1.mag_dB - magTrue1));
errPh1  = max(abs(res1.phase_deg - phTrue1));
fprintf('[Test 1] First-Order LPF (10 Hz ~ 10 kHz): max |dMag| = %.4f dB, max |dPhase| = %.4f deg\n', ...
    errMag1, errPh1);
assert(errMag1 < 0.10, 'Test 1 failed: magnitude error %.4f dB >= 0.10 dB', errMag1);
assert(errPh1  < 0.50, 'Test 1 failed: phase error %.4f deg >= 0.50 deg', errPh1);

ref1 = struct('freq_Hz', plan1.freq_Hz, 'mag_dB', magTrue1, 'phase_deg', phTrue1, ...
              'label', 'Analytical Discrete LPF');
sfra_plot_bode(res1, cfg1, ref1);

%% -------------------- Test 2: 50 Hz 311 V 强基波干扰正交抑制 --------------------
cfg2 = sfra_presets('default');
cfg2.presetName    = 'self_50hz_reject';
cfg2.fs            = 50000;
cfg2.fStart        = 25;
cfg2.fStop         = 2500;
cfg2.ptsPerDec     = 10;
cfg2.amp           = 5.0;
cfg2.minMeasSec    = 0.10;
cfg2.maxMeasSec    = 1.60;
cfg2.measureType   = 'plant';
cfg2.phaseWrapMode = 'pm180';
cfg2 = sfra_presets('apply_line_sync', cfg2, 'align50');
cfg2.titleEn       = 'Self-Test 50 Hz 311V Fundamental Rejection (20 ms Aligned)';
plan2 = sfra_plan_freqs(cfg2);

% 被测对象为已知一阶低通，但反馈端额外叠加 311.127 V / 50 Hz 强基波 + 15 V / 150 Hz 谐波
wLine = 2 * pi * 50 / cfg2.fs;
raw2 = run_dsp_sim_sweep(plan2, @(x, st) step_lpf_with_50hz(x, st, aLpf, wLine), [0; 0]);
res2 = sfra_postprocess(plan2, raw2, cfg2);

zInv2 = exp(-1i * 2 * pi * plan2.freq_Hz / cfg2.fs);
Htrue2 = aLpf ./ (1 - (1 - aLpf) * zInv2);
magTrue2 = 20 * log10(abs(Htrue2));
phTrue2  = unwrap(angle(Htrue2)) * (180 / pi);

errMag2 = max(abs(res2.mag_dB - magTrue2));
errPh2  = max(abs(res2.phase_deg - phTrue2));
fprintf('[Test 2] 311V 50Hz Rejection (20ms aligned): max |dMag| = %.4f dB, max |dPhase| = %.4f deg\n', ...
    errMag2, errPh2);
assert(errMag2 < 0.20, 'Test 2 failed: magnitude error %.4f dB >= 0.20 dB', errMag2);
assert(errPh2  < 1.00, 'Test 2 failed: phase error %.4f deg >= 1.00 deg', errPh2);

%% -------------------- Test 3: 含 RHPZ 开环增益裕度提取校验 --------------------
cfg3 = sfra_presets('default');
cfg3.presetName    = 'self_rhpz';
cfg3.measureType   = 'open_loop';
cfg3.phaseWrapMode = 'neg360';
cfg3.fs            = 5000;
cfg3.fStart        = 5;
cfg3.fStop         = 1200;
cfg3.ptsPerDec     = 18;
cfg3.amp           = 1.0;
cfg3.settleCycles  = 5;
cfg3.minSettleSec  = 0.05;
cfg3.maxSettleSec  = 0.80;
cfg3.measCycles    = 10;
cfg3.minMeasSec    = 0.10;
cfg3.maxMeasSec    = 2.00;
cfg3 = sfra_presets('apply_line_sync', cfg3, 'avoid100');
cfg3.titleEn       = 'Self-Test Open-Loop Gain with RHPZ (fs = 5 kHz)';
plan3 = sfra_plan_freqs(cfg3);

% 解析连续模型 T(s) = w_i * (1 - s/w_z) / (s * (1 + s/w_p))
% 设 w_i = 2*pi*120, w_p = 2*pi*450, w_z = 2*pi*900 (RHPZ)
wi = 2 * pi * 120;
wp = 2 * pi * 450;
wz = 2 * pi * 900;
sVec = 1i * 2 * pi * plan3.freq_Hz;
Ttrue = (wi * (1 - sVec / wz)) ./ (sVec .* (1 + sVec / wp));

% 用离散 Tustin 等效差分方程仿真开环 T(s)（直接输入误差 x -> 输出 y）
Ts3 = 1 / cfg3.fs;
[bT, aT] = build_tustin_rhpz_loop(wi, wp, wz, Ts3);
raw3 = run_dsp_sim_sweep(plan3, @(x, st) step_iir2(x, st, bT, aT), zeros(4, 1));
res3 = sfra_postprocess(plan3, raw3, cfg3);

% 离散参考响应
zInv3 = exp(-1i * 2 * pi * plan3.freq_Hz / cfg3.fs);
Htrue3 = (bT(1) + bT(2)*zInv3 + bT(3)*(zInv3.^2)) ./ (1 + aT(2)*zInv3 + aT(3)*(zInv3.^2));
magTrue3 = 20 * log10(abs(Htrue3));
phTrue3  = unwrap(angle(Htrue3)) * (180 / pi);
while phTrue3(1) > 0, phTrue3 = phTrue3 - 360; end

% 对比裕度
refRes3 = sfra_postprocess(plan3, ...
    struct('XI', ones(size(Htrue3)), 'XQ', zeros(size(Htrue3)), ...
           'YI', real(Htrue3), 'YQ', -imag(Htrue3)), cfg3);

fprintf('[Test 3] RHPZ Loop Margins:\n');
fprintf('         Sim : fc = %.2f Hz, PM = %.2f deg, f180 = %.2f Hz, GM = %.2f dB\n', ...
    res3.fc_Hz, res3.PM_deg, res3.f180_Hz, res3.GM_dB);
fprintf('         Ref : fc = %.2f Hz, PM = %.2f deg, f180 = %.2f Hz, GM = %.2f dB\n', ...
    refRes3.fc_Hz, refRes3.PM_deg, refRes3.f180_Hz, refRes3.GM_dB);

assert(abs(res3.fc_Hz - refRes3.fc_Hz) / refRes3.fc_Hz < 0.02, 'Test 3 failed: fc mismatch.');
assert(abs(res3.PM_deg - refRes3.PM_deg) < 1.0, 'Test 3 failed: PM mismatch.');
assert(abs(res3.GM_dB - refRes3.GM_dB) < 0.5, 'Test 3 failed: GM mismatch.');

ref3 = struct('freq_Hz', plan3.freq_Hz, 'mag_dB', magTrue3, 'phase_deg', phTrue3, ...
              'label', 'Exact Discrete RHPZ Model');
sfra_plot_bode(res3, cfg3, ref3);

fprintf('\n>>> ALL 3 OFFLINE SFRA SELF-TESTS PASSED! <<<\n');

%% ==================== 本地 DSP 精确仿真辅助函数 ====================
function raw = run_dsp_sim_sweep(plan, stepPlantFn, initState)
% 按 APP/sfra.c 单精度内核与 ASCII 协议编解码逐频点仿真扫频。
    nPts = numel(plan.freq_Hz);
    raw = struct('XI', zeros(nPts, 1), 'XQ', zeros(nPts, 1), ...
                 'YI', zeros(nPts, 1), 'YQ', zeros(nPts, 1));

    for k = 1:nPts
        % 模拟串口命令打包与 DSP 侧单精度解析
        cmd = sprintf('M,%d,%.7e,%.7e,%.6g,%u,%u', ...
            plan.id(k), plan.k1(k), plan.k2(k), plan.amp(k), ...
            uint32(plan.settleN(k)), uint32(plan.measN(k)));
        assert(strlength(cmd) < 95, 'Command exceeds 95 bytes: %s', cmd);

        k1f  = single(plan.k1(k));
        k2f  = single(plan.k2(k));
        ampf = single(plan.amp(k));
        settleN = plan.settleN(k);
        measN   = plan.measN(k);

        s = single(0.0);
        c = single(1.0);
        sumXI = single(0.0);
        sumXQ = single(0.0);
        sumYI = single(0.0);
        sumYQ = single(0.0);
        st = initState;

        totalN = settleN + measN;
        for n = 1:totalN
            % SFRA_Inject
            xInj = double(ampf * s);
            [yOut, st] = stepPlantFn(xInj, st);

            % SFRA_Collect（单精度累加）
            if n > settleN
                xf = single(xInj);
                yf = single(yOut);
                sumXI = sumXI + xf * c;
                sumXQ = sumXQ + xf * s;
                sumYI = sumYI + yf * c;
                sumYQ = sumYQ + yf * s;
            end

            % 增量旋转 + 一步牛顿归一（与 APP/sfra.c 完全一致）
            sNext = s - k1f * s + k2f * c;
            cNext = c - k1f * c - k2f * s;
            normVal = single(1.5) - single(0.5) * (sNext * sNext + cNext * cNext);
            s = sNext * normVal;
            c = cNext * normVal;
        end

        % 模拟 DSP 6 位有效数字科学计数法打包与 MATLAB 解析
        invN = single(1.0) / single(measN);
        respLine = sprintf('R,%d,%.5e,%.5e,%.5e,%.5e', ...
            plan.id(k), double(sumXI * invN), double(sumXQ * invN), ...
            double(sumYI * invN), double(sumYQ * invN));
        vals = sscanf(respLine, 'R,%d,%f,%f,%f,%f');
        assert(numel(vals) == 5 && vals(1) == plan.id(k), 'Response parse failed.');

        raw.XI(k) = vals(2);
        raw.XQ(k) = vals(3);
        raw.YI(k) = vals(4);
        raw.YQ(k) = vals(5);
    end
end

function [y, st] = step_lpf(x, st, a)
% 离散一阶低通：y[n] = y[n-1] + a*(x[n] - y[n-1])
    y = st + a * (x - st);
    st = y;
end

function [y, st] = step_lpf_with_50hz(x, st, a, wLine)
% 离散一阶低通 + 311.127 V 50 Hz 基波 + 15 V 150 Hz 三次谐波强干扰
    yFilt = st(1) + a * (x - st(1));
    nIdx  = st(2);
    dist  = 311.127 * sin(wLine * nIdx) + 15.0 * sin(3 * wLine * nIdx + 0.4);
    y = yFilt + dist;
    st = [yFilt; nIdx + 1];
end

function [b, a] = build_tustin_rhpz_loop(wi, wp, wz, Ts)
% 用 Tustin 双线性变换 s = (2/Ts)*(1 - z^-1)/(1 + z^-1) 离散化 T(s) = wi*(1 - s/wz)/(s*(1 + s/wp))
    K = 2 / Ts;
    % 分子: wi * (1 + z^-1) * (1 - (K/wz)*(1 - z^-1)/(1 + z^-1)) * (1 + z^-1)
    % 化简为二次多项式 B(z^-1) / A(z^-1)
    num0 = wi * (1 - K / wz);
    num1 = wi * 2;
    num2 = wi * (1 + K / wz);

    den0 = K * (1 + K / wp);
    den1 = -2 * K * K / wp;
    den2 = -K * (1 - K / wp);

    b = [num0, num1, num2] / den0;
    a = [1.0, den1 / den0, den2 / den0];
end

function [y, st] = step_iir2(x, st, b, a)
% 二阶直接型差分方程执行一步（st = [x1; x2; y1; y2]）
    y = b(1)*x + b(2)*st(1) + b(3)*st(2) - a(2)*st(3) - a(3)*st(4);
    st = [x; st(1); y; st(3)];
end
