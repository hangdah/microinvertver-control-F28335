function fig = sfra_plot_bode(res, cfg, refModel, opts)
% SFRA_PLOT_BODE 绘制标准英文标注双子图 Bode 图，并附带手动保存数据与图片按钮。
%
% 输入:
%   res      - sfra_postprocess() 返回的结果结构体
%   cfg      - 配置结构体（读取 titleEn、presetName 与 measureType）
%   refModel - 可选参考模型结构体（可省略或传 []），含 .freq_Hz, .mag_dB, .phase_deg, .label
%   opts     - 可选显示选项结构体（可省略）:
%              .showSaveButtons (默认 true，在图窗右上角添加手动 Save Data / Save PNG 按钮)
%              .visible         (默认 'on'，设为 'off' 可用于后台离线导出高清图)
%
% 输出:
%   fig      - 生成的 figure 句柄

    if nargin < 3
        refModel = [];
    end
    if nargin < 4 || isempty(opts)
        opts = struct();
    end
    if ~isfield(opts, 'showSaveButtons')
        opts.showSaveButtons = true;
    end
    if ~isfield(opts, 'visible')
        opts.visible = 'on';
    end

    fig = figure('Color', 'w', 'Position', [120, 90, 940, 700], ...
        'Visible', opts.visible, ...
        'Name', ['SFRA Bode - ' char(cfg.presetName)]);

    % -------------------- 上子图：幅频特性 Magnitude (dB) --------------------
    ax1 = subplot(2, 1, 1);
    hold(ax1, 'on');
    grid(ax1, 'on');
    set(ax1, 'XScale', 'log', 'XMinorGrid', 'on', 'YMinorGrid', 'on', 'Box', 'on');

    hMeasMag = semilogx(ax1, res.freq_Hz, res.mag_dB, '-o', ...
        'LineWidth', 1.6, 'MarkerSize', 4.5, 'Color', [0.00, 0.45, 0.74], ...
        'DisplayName', 'Measured SFRA');

    if any(res.clipMask)
        semilogx(ax1, res.freq_Hz(res.clipMask), res.mag_dB(res.clipMask), 'rx', ...
            'LineWidth', 1.6, 'MarkerSize', 8, 'DisplayName', 'Clipping Warning');
    end

    if ~isempty(refModel)
        refLabel = 'Reference Model';
        if isfield(refModel, 'label') && ~isempty(refModel.label)
            refLabel = char(refModel.label);
        end
        semilogx(ax1, refModel.freq_Hz, refModel.mag_dB, '--', ...
            'LineWidth', 1.5, 'Color', [0.85, 0.33, 0.10], ...
            'DisplayName', refLabel);
    end

    yline(ax1, 0, ':', 'Color', [0.35, 0.35, 0.35], 'LineWidth', 1.0, 'HandleVisibility', 'off');
    if strcmpi(char(cfg.measureType), 'open_loop')
        if ~isnan(res.fc_Hz)
            xline(ax1, res.fc_Hz, '--', 'Color', [0.15, 0.60, 0.25], 'LineWidth', 1.1, ...
                'HandleVisibility', 'off');
            semilogx(ax1, res.fc_Hz, 0, 's', 'MarkerSize', 7, ...
                'MarkerFaceColor', [0.15, 0.60, 0.25], 'MarkerEdgeColor', 'k', ...
                'DisplayName', sprintf('fc = %.1f Hz', res.fc_Hz));
        end
        if ~isnan(res.f180_Hz) && ~isnan(res.GM_dB)
            xline(ax1, res.f180_Hz, '--', 'Color', [0.64, 0.08, 0.18], 'LineWidth', 1.1, ...
                'HandleVisibility', 'off');
            semilogx(ax1, [res.f180_Hz, res.f180_Hz], [-res.GM_dB, 0], '-', ...
                'Color', [0.64, 0.08, 0.18], 'LineWidth', 2.0, ...
                'DisplayName', sprintf('GM = %.2f dB @ %.1f Hz', res.GM_dB, res.f180_Hz));
        end
    end

    ylabel(ax1, 'Magnitude (dB)', 'FontWeight', 'bold');
    title(ax1, build_title_text(res, cfg), 'Interpreter', 'none', 'FontWeight', 'bold');
    legend(ax1, 'Location', 'southwest', 'Interpreter', 'none');
    uistack(hMeasMag, 'top');

    % -------------------- 下子图：相频特性 Phase (deg) --------------------
    ax2 = subplot(2, 1, 2);
    hold(ax2, 'on');
    grid(ax2, 'on');
    set(ax2, 'XScale', 'log', 'XMinorGrid', 'on', 'YMinorGrid', 'on', 'Box', 'on');

    hMeasPh = semilogx(ax2, res.freq_Hz, res.phase_deg, '-o', ...
        'LineWidth', 1.6, 'MarkerSize', 4.5, 'Color', [0.00, 0.45, 0.74], ...
        'DisplayName', 'Measured SFRA');

    if any(res.clipMask)
        semilogx(ax2, res.freq_Hz(res.clipMask), res.phase_deg(res.clipMask), 'rx', ...
            'LineWidth', 1.6, 'MarkerSize', 8, 'DisplayName', 'Clipping Warning');
    end

    if ~isempty(refModel)
        refLabel = 'Reference Model';
        if isfield(refModel, 'label') && ~isempty(refModel.label)
            refLabel = char(refModel.label);
        end
        semilogx(ax2, refModel.freq_Hz, refModel.phase_deg, '--', ...
            'LineWidth', 1.5, 'Color', [0.85, 0.33, 0.10], ...
            'DisplayName', refLabel);
    end

    yline(ax2, -180, ':', 'Color', [0.64, 0.08, 0.18], 'LineWidth', 1.0, 'HandleVisibility', 'off');
    if strcmpi(char(cfg.measureType), 'open_loop')
        if ~isnan(res.fc_Hz) && ~isnan(res.PM_deg)
            xline(ax2, res.fc_Hz, '--', 'Color', [0.15, 0.60, 0.25], 'LineWidth', 1.1, ...
                'HandleVisibility', 'off');
            phaseAtFc = res.PM_deg - 180;
            semilogx(ax2, [res.fc_Hz, res.fc_Hz], [-180, phaseAtFc], '-', ...
                'Color', [0.15, 0.60, 0.25], 'LineWidth', 2.0, ...
                'DisplayName', sprintf('PM = %.1f deg @ %.1f Hz', res.PM_deg, res.fc_Hz));
        end
        if ~isnan(res.f180_Hz)
            xline(ax2, res.f180_Hz, '--', 'Color', [0.64, 0.08, 0.18], 'LineWidth', 1.1, ...
                'HandleVisibility', 'off');
        end
    end

    xlabel(ax2, 'Frequency (Hz)', 'FontWeight', 'bold');
    ylabel(ax2, 'Phase (deg)', 'FontWeight', 'bold');
    legend(ax2, 'Location', 'southwest', 'Interpreter', 'none');
    uistack(hMeasPh, 'top');

    % 联动双子图横坐标范围与缩放
    fMin = min(res.freq_Hz);
    fMax = max(res.freq_Hz);
    xlim(ax1, [fMin * 0.9, fMax * 1.1]);
    linkaxes([ax1, ax2], 'x');

    % 可选添加图窗右上角手动保存按钮（导出 PNG 前自动临时隐藏）
    if opts.showSaveButtons
        btnSaveData = uicontrol(fig, 'Style', 'pushbutton', ...
            'String', 'Save Data', ...
            'Units', 'normalized', 'Position', [0.76, 0.955, 0.105, 0.036], ...
            'FontSize', 9, 'Callback', @(~, ~) on_save_data(res, cfg));
        btnSavePng = uicontrol(fig, 'Style', 'pushbutton', ...
            'String', 'Save PNG', ...
            'Units', 'normalized', 'Position', [0.875, 0.955, 0.105, 0.036], ...
            'FontSize', 9);
        set(btnSavePng, 'Callback', @(~, ~) on_save_png(fig, cfg, [btnSaveData, btnSavePng]));
    end
end

function on_save_data(res, cfg)
% 手动弹出保存对话框导出 .mat 或 .csv（选 .mat 时同时保存同名 .csv 便于查阅）。
    defaultDir = get_default_results_dir();
    stamp = datestr(now, 'yyyymmdd_HHMMSS');
    tag = sfra_presets('sanitize_tag', cfg.presetName);
    defaultName = fullfile(defaultDir, sprintf('sfra_%s_%s.mat', tag, stamp));

    [fileName, pathName, filterIdx] = uiputfile( ...
        {'*.mat', 'MAT + CSV Data (*.mat, *.csv)'; ...
         '*.csv', 'CSV Table Only (*.csv)'}, ...
        'Save SFRA Data', defaultName);
    if isequal(fileName, 0)
        return;
    end

    fullPath = fullfile(pathName, fileName);
    [fDir, fBase, ~] = fileparts(fullPath);

    tbl = table(res.freq_Hz, res.mag_dB, res.phase_deg, ...
        res.XI, res.XQ, res.YI, res.YQ, res.X_amp, res.Y_amp, ...
        'VariableNames', {'freq_Hz', 'mag_dB', 'phase_deg', ...
                          'XI', 'XQ', 'YI', 'YQ', 'X_amp', 'Y_amp'});

    if filterIdx == 1
        matPath = fullfile(fDir, [fBase '.mat']);
        csvPath = fullfile(fDir, [fBase '.csv']);
        save(matPath, 'cfg', 'res');
        writetable(tbl, csvPath);
        fprintf('Saved MAT : %s\nSaved CSV : %s\n', matPath, csvPath);
    else
        csvPath = fullfile(fDir, [fBase '.csv']);
        writetable(tbl, csvPath);
        fprintf('Saved CSV : %s\n', csvPath);
    end
end

function on_save_png(fig, cfg, btnHandles)
% 手动弹出保存对话框导出 200 DPI PNG，导出期间临时隐藏图窗按钮。
    defaultDir = get_default_results_dir();
    stamp = datestr(now, 'yyyymmdd_HHMMSS');
    tag = sfra_presets('sanitize_tag', cfg.presetName);
    defaultName = fullfile(defaultDir, sprintf('sfra_%s_%s.png', tag, stamp));

    [fileName, pathName] = uiputfile({'*.png', 'PNG Image (*.png)'}, 'Save Bode Figure', defaultName);
    if isequal(fileName, 0)
        return;
    end

    pngPath = fullfile(pathName, fileName);
    set(btnHandles, 'Visible', 'off');
    restoreBtns = onCleanup(@() set_visible_safe(btnHandles, 'on')); %#ok<NASGU>
    drawnow;
    print(fig, pngPath, '-dpng', '-r200');
    fprintf('Saved PNG : %s\n', pngPath);
end

function set_visible_safe(handles, state)
% 安全恢复控件可见性。
    for i = 1:numel(handles)
        if isvalid(handles(i))
            set(handles(i), 'Visible', state);
        end
    end
end

function resultsDir = get_default_results_dir()
% 获取并按需创建默认结果保存目录 sfra/matlab/results/。
    scriptDir  = fileparts(mfilename('fullpath'));
    resultsDir = fullfile(scriptDir, 'results');
    if ~exist(resultsDir, 'dir')
        mkdir(resultsDir);
    end
end

function titleText = build_title_text(res, cfg)
% 组合英文主标题与稳定裕度摘要（开环测试时显示 fc / PM / GM）。
    baseTitle = char(cfg.titleEn);
    if strcmpi(char(cfg.measureType), 'open_loop')
        fcStr = format_metric(res.fc_Hz, '%.1f Hz');
        pmStr = format_metric(res.PM_deg, '%.1f deg');
        gmStr = format_metric(res.GM_dB, '%.2f dB');
        titleText = sprintf('%s  |  fc = %s, PM = %s, GM = %s', baseTitle, fcStr, pmStr, gmStr);
    else
        titleText = baseTitle;
    end
end

function s = format_metric(val, fmt)
% 将 NaN 格式化为 N/A，其余按格式串输出。
    if isnan(val)
        s = 'N/A';
    else
        s = sprintf(fmt, val);
    end
end
