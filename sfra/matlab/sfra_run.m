% SFRA_RUN F28335 SFRA 联机扫频主入口脚本。
%
% 使用前准备（详见 md/sfra.md 第六章）:
%   1. DSP 端开启 SFRA_ENABLE=1，完成 3 处基础挂载并在待测环路插入 1 对探针；
%   2. 按被测物理量确认 APP/sfra.c 中的 Config.MaxAmp 安全上限；
%   3. 使用电气隔离 USB-TTL 模块连接 F28335 GPIO35(TX) / GPIO36(RX) / GND；
%   4. 修改下方用户配置区的 portName 与 presetName 后直接运行本脚本。
%
% 安全提示:
%   运行期间随时按 Ctrl+C，脚本将通过 onCleanup 自动向 DSP 发送 "S\n" 停止正弦注入并释放串口。

clear; clc;

%% ==================== 1. 用户配置区 ====================
portName       = 'COM3';            % 修改为实际串口号（可用 serialportlist 查看）
presetName     = 'default';         % 'default' 或在 sfra_gui 中保存的自定义预设名称
enableLivePlot = true;              % true: 每测完 1 点实时刷新英文 Bode 预览图
saveResults    = false;             % 默认关闭自动保存；请使用 Bode 图窗右上角按钮手动保存（或改为 true）

% 加载配置；可按需自由改名、选模式或微调参数（无需保存预设也能直接扫）
cfg = sfra_presets(presetName);
% cfg.presetName  = 'boost_gid_24V';
% cfg.measureType = 'plant';        % 'plant' | 'open_loop' | 'closed_loop'
% cfg = sfra_presets('apply_line_sync', cfg, 'none'); % 'none' | 'avoid100' | 'align50'
% cfg.fs     = 50000;
% cfg.fStart = 50;
% cfg.fStop  = 10000;
% cfg.amp    = 0.005;
% cfg.ampSchedule = [50, 0.005; 1000, 0.01; 10000, 0.02];

%% ==================== 2. 生成扫频计划 ====================
plan = sfra_plan_freqs(cfg);
nPts = numel(plan.freq_Hz);

fprintf('============================================================\n');
fprintf('SFRA Preset      : %s (%s)\n', cfg.presetName, cfg.measureType);
fprintf('Serial Port      : %s @ %d bps\n', portName, cfg.baudRate);
fprintf('Sampling Rate fs : %.1f Hz\n', cfg.fs);
fprintf('Sweep Range      : %.2f Hz -> %.2f Hz (%d points)\n', ...
    plan.freq_Hz(1), plan.freq_Hz(end), nPts);
fprintf('Estimated Time   : %.1f s\n', plan.totalEstSec);
fprintf('============================================================\n');

%% ==================== 3. 打开串口并绑定安全清理 ====================
sp = sfra_comm('open', portName, cfg.baudRate);
cleanupObj = onCleanup(@() sfra_comm('close', sp)); %#ok<NASGU>

fprintf('Testing connection ("P") ... ');
if ~sfra_comm('ping', sp)
    error('sfra_run:ConnectFailed', ...
        'No "OK,SFRA" response from DSP on %s. Check wiring (GPIO35/36), baud rate, and POWER_CFG_SFRA_ENABLE.', ...
        portName);
end
fprintf('OK (OK,SFRA)\n');

%% ==================== 4. 初始化实时预览图 ====================
raw = struct('XI', nan(nPts, 1), 'XQ', nan(nPts, 1), ...
             'YI', nan(nPts, 1), 'YQ', nan(nPts, 1), ...
             'retries', zeros(nPts, 1));

if enableLivePlot
    figLive = figure('Color', 'w', 'Position', [100, 100, 860, 620], ...
        'Name', ['SFRA Live Preview - ' cfg.presetName]);
    axL1 = subplot(2, 1, 1);
    hLiveMag = semilogx(axL1, NaN, NaN, '-o', 'LineWidth', 1.4, 'MarkerSize', 4.5);
    grid(axL1, 'on'); set(axL1, 'XMinorGrid', 'on', 'YMinorGrid', 'on');
    xlim(axL1, [plan.freq_Hz(1) * 0.9, plan.freq_Hz(end) * 1.1]);
    ylabel(axL1, 'Magnitude (dB)', 'FontWeight', 'bold');
    title(axL1, ['Live SFRA Sweep: ' cfg.titleEn], 'Interpreter', 'none', 'FontWeight', 'bold');

    axL2 = subplot(2, 1, 2);
    hLivePh = semilogx(axL2, NaN, NaN, '-o', 'LineWidth', 1.4, 'MarkerSize', 4.5);
    grid(axL2, 'on'); set(axL2, 'XMinorGrid', 'on', 'YMinorGrid', 'on');
    xlim(axL2, [plan.freq_Hz(1) * 0.9, plan.freq_Hz(end) * 1.1]);
    xlabel(axL2, 'Frequency (Hz)', 'FontWeight', 'bold');
    ylabel(axL2, 'Phase (deg)', 'FontWeight', 'bold');
    linkaxes([axL1, axL2], 'x');
end

%% ==================== 5. 逐频点执行扫频 ====================
fprintf('\n%5s | %10s | %9s | %10s | %10s | %s\n', ...
    'Idx', 'Freq (Hz)', 'Mag (dB)', 'Phase(deg)', 'X_amp', 'Status');
fprintf('-----------------------------------------------------------------\n');

tSweepStart = tic;
for k = 1:nPts
    pt = sfra_comm('measure', sp, plan.id(k), plan.k1(k), plan.k2(k), ...
        plan.amp(k), plan.settleN(k), plan.measN(k), plan.timeoutSec(k), cfg.maxRetries);

    raw.XI(k)      = pt.XI;
    raw.XQ(k)      = pt.XQ;
    raw.YI(k)      = pt.YI;
    raw.YQ(k)      = pt.YQ;
    raw.retries(k) = pt.retries;

    % 单点即时幅相与状态打印
    Xk = pt.XI - 1i * pt.XQ;
    Yk = pt.YI - 1i * pt.YQ;
    xAmp = 2 * abs(Xk);
    if abs(Xk) > 1e-12
        Hk = Yk / Xk;
        magK = 20 * log10(abs(Hk));
        phK  = angle(Hk) * (180 / pi);
    else
        magK = NaN;
        phK  = NaN;
    end

    statusStr = 'OK';
    if (strcmpi(cfg.measureType, 'plant') || strcmpi(cfg.measureType, 'closed_loop')) && ...
            (xAmp < 0.80 * plan.amp(k))
        statusStr = 'WARN:CLIP';
    elseif pt.retries > 0
        statusStr = sprintf('OK(retry=%d)', pt.retries);
    end

    fprintf('%2d/%2d | %10.2f | %9.2f | %10.2f | %10.4g | %s\n', ...
        k, nPts, plan.freq_Hz(k), magK, phK, xAmp, statusStr);

    % 增量刷新实时预览图
    if enableLivePlot && isvalid(figLive)
        Xsub = raw.XI(1:k) - 1i * raw.XQ(1:k);
        Ysub = raw.YI(1:k) - 1i * raw.YQ(1:k);
        Hsub = Ysub ./ Xsub;
        set(hLiveMag, 'XData', plan.freq_Hz(1:k), 'YData', 20 * log10(abs(Hsub)));
        set(hLivePh,  'XData', plan.freq_Hz(1:k), 'YData', unwrap(angle(Hsub)) * (180 / pi));
        drawnow limitrate;
    end
end

% 扫频完毕立即显式停止 DSP 注入
sfra_comm('stop', sp);
elapsedSec = toc(tSweepStart);

%% ==================== 6. 后处理、绘图与数据保存 ====================
res = sfra_postprocess(plan, raw, cfg);

fprintf('\n==================== Sweep Summary ====================\n');
fprintf('Completed %d points in %.1f s (total retries: %d)\n', nPts, elapsedSec, sum(raw.retries));
if strcmpi(cfg.measureType, 'open_loop')
    fprintf('Crossover Frequency fc : %.2f Hz\n', res.fc_Hz);
    fprintf('Phase Margin PM        : %.2f deg\n', res.PM_deg);
    fprintf('Phase Crossover f180   : %.2f Hz\n', res.f180_Hz);
    fprintf('Gain Margin GM         : %.2f dB\n', res.GM_dB);
end
if any(res.clipMask)
    fprintf('[WARN] %d points flagged for possible excitation clipping (X_amp < 0.8*amp).\n', ...
        sum(res.clipMask));
end
fprintf('=======================================================\n');

figFinal = sfra_plot_bode(res, cfg);

if ~saveResults
    fprintf('Auto-save is OFF. Use "Save Data" / "Save PNG" buttons on the Bode figure to save manually.\n');
else
    scriptDir  = fileparts(mfilename('fullpath'));
    resultsDir = fullfile(scriptDir, 'results');
    if ~exist(resultsDir, 'dir')
        mkdir(resultsDir);
    end
    stamp    = datestr(now, 'yyyymmdd_HHMMSS');
    tag      = sfra_presets('sanitize_tag', cfg.presetName);
    baseName = sprintf('sfra_%s_%s', tag, stamp);

    matPath = fullfile(resultsDir, [baseName '.mat']);
    csvPath = fullfile(resultsDir, [baseName '.csv']);
    pngPath = fullfile(resultsDir, [baseName '.png']);

    save(matPath, 'cfg', 'plan', 'raw', 'res', 'elapsedSec');

    tbl = table(res.freq_Hz, res.mag_dB, res.phase_deg, ...
        res.XI, res.XQ, res.YI, res.YQ, res.X_amp, res.Y_amp, ...
        'VariableNames', {'freq_Hz', 'mag_dB', 'phase_deg', ...
                          'XI', 'XQ', 'YI', 'YQ', 'X_amp', 'Y_amp'});
    writetable(tbl, csvPath);
    print(figFinal, pngPath, '-dpng', '-r200');

    fprintf('Saved MAT : %s\n', matPath);
    fprintf('Saved CSV : %s\n', csvPath);
    fprintf('Saved PNG : %s\n', pngPath);
end
