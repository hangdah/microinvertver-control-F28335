function sfra_gui(exitOnClose)
% SFRA_GUI F28335 SFRA 轻量上位机图形界面（纯基础 MATLAB，零工具箱依赖，纯手动保存）。
%
% 命令行直接启动方式（不打开 MATLAB 桌面）:
%   1) 运行同目录脚本: .\matlab\sfra\launch_sfra_gui.bat
%   2) 或在终端执行:   matlab -nosplash -nodesktop -minimize -r "cd('matlab/sfra'); sfra_gui(true)"
%
% 参数:
%   exitOnClose - 可选逻辑值（默认 false）。设为 true 时，关闭上位机窗口将自动退出后台 MATLAB。
%
% 特点:
%   - 不自动保存任何数据或图片；仅在点击 "Save Data" 或 "Save PNG" 按钮后弹出保存对话框；
%   - 关闭窗口或点击 "Stop (S)" 时自动向 DSP 发送 "S\n" 停止正弦注入并释放串口；
%   - 内置 "Offline Demo" 按钮，无需连接硬件即可体验实时扫频与手动保存流程。

    if nargin < 1 || isempty(exitOnClose)
        exitOnClose = false;
    end

    % 共享应用状态
    app = struct();
    app.exitOnClose   = logical(exitOnClose);
    app.sp            = [];
    app.running       = false;
    app.stopRequested = false;
    app.cfg           = sfra_presets('self_lpf');
    app.lastCfg       = [];
    app.lastPlan      = [];
    app.lastRaw       = [];
    app.lastRes       = [];
    app.helpFig       = [];

    presetKeys = {'self_lpf', 'boost_gid', 'boost_ti', 'boost_tv75', 'inv_ti', 'inv_tv'};

    % ==================== 创建主窗口（居中 1180 x 720） ====================
    scr = get(0, 'ScreenSize');
    winW = 1180;
    winH = 720;
    winX = max(40, round((scr(3) - winW) / 2));
    winY = max(40, round((scr(4) - winH) / 2));

    fig = figure('Name', 'F28335 SFRA Host Utility', ...
        'NumberTitle', 'off', 'Color', [0.97, 0.97, 0.98], ...
        'MenuBar', 'none', 'ToolBar', 'figure', ...
        'Position', [winX, winY, winW, winH], ...
        'CloseRequestFcn', @on_close_window);

    % ==================== 左侧控制面板 ====================
    leftPanel = uipanel(fig, 'Title', 'SFRA Control Panel', ...
        'FontSize', 10, 'FontWeight', 'bold', ...
        'BackgroundColor', [0.97, 0.97, 0.98], ...
        'Units', 'normalized', 'Position', [0.012, 0.02, 0.255, 0.96]);

    % --- 1. 串口连接区 ---
    pSerial = uipanel(leftPanel, 'Title', '1. Serial (SCI-A)', ...
        'FontWeight', 'bold', 'BackgroundColor', [0.97, 0.97, 0.98], ...
        'Units', 'normalized', 'Position', [0.04, 0.80, 0.92, 0.18]);

    uicontrol(pSerial, 'Style', 'text', 'String', 'Port:', ...
        'HorizontalAlignment', 'left', 'BackgroundColor', [0.97, 0.97, 0.98], ...
        'Units', 'normalized', 'Position', [0.04, 0.65, 0.24, 0.22]);
    hPort = uicontrol(pSerial, 'Style', 'popupmenu', 'String', {'COM3'}, ...
        'BackgroundColor', 'w', ...
        'Units', 'normalized', 'Position', [0.28, 0.66, 0.42, 0.24]);
    hBtnRefresh = uicontrol(pSerial, 'Style', 'pushbutton', 'String', 'Refresh', ...
        'Units', 'normalized', 'Position', [0.73, 0.65, 0.23, 0.25], ...
        'Callback', @on_refresh_ports);

    uicontrol(pSerial, 'Style', 'text', 'String', 'Baud:', ...
        'HorizontalAlignment', 'left', 'BackgroundColor', [0.97, 0.97, 0.98], ...
        'Units', 'normalized', 'Position', [0.04, 0.34, 0.24, 0.22]);
    hBaud = uicontrol(pSerial, 'Style', 'edit', 'String', '115200', ...
        'BackgroundColor', 'w', ...
        'Units', 'normalized', 'Position', [0.28, 0.35, 0.42, 0.24]);
    hBtnPing = uicontrol(pSerial, 'Style', 'pushbutton', 'String', 'Ping', ...
        'Units', 'normalized', 'Position', [0.73, 0.34, 0.23, 0.25], ...
        'Callback', @on_ping_dsp);

    hConnLabel = uicontrol(pSerial, 'Style', 'text', 'String', 'Link: Idle', ...
        'HorizontalAlignment', 'left', 'ForegroundColor', [0.3, 0.3, 0.3], ...
        'BackgroundColor', [0.97, 0.97, 0.98], ...
        'Units', 'normalized', 'Position', [0.04, 0.05, 0.92, 0.22]);

    % --- 2. 扫频参数区 ---
    pCfg = uipanel(leftPanel, 'Title', '2. Sweep Parameters', ...
        'FontWeight', 'bold', 'BackgroundColor', [0.97, 0.97, 0.98], ...
        'Units', 'normalized', 'Position', [0.04, 0.47, 0.92, 0.31]);

    uicontrol(pCfg, 'Style', 'text', 'String', 'Preset:', ...
        'HorizontalAlignment', 'left', 'BackgroundColor', [0.97, 0.97, 0.98], ...
        'Units', 'normalized', 'Position', [0.04, 0.82, 0.34, 0.13]);
    hPreset = uicontrol(pCfg, 'Style', 'popupmenu', 'String', presetKeys, ...
        'BackgroundColor', 'w', ...
        'Units', 'normalized', 'Position', [0.40, 0.83, 0.56, 0.13], ...
        'Callback', @on_preset_changed);

    uicontrol(pCfg, 'Style', 'text', 'String', 'fs (Hz):', ...
        'HorizontalAlignment', 'left', 'BackgroundColor', [0.97, 0.97, 0.98], ...
        'Units', 'normalized', 'Position', [0.04, 0.66, 0.34, 0.13]);
    hFs = uicontrol(pCfg, 'Style', 'edit', 'BackgroundColor', 'w', ...
        'Units', 'normalized', 'Position', [0.40, 0.67, 0.56, 0.13]);

    uicontrol(pCfg, 'Style', 'text', 'String', 'fStart (Hz):', ...
        'HorizontalAlignment', 'left', 'BackgroundColor', [0.97, 0.97, 0.98], ...
        'Units', 'normalized', 'Position', [0.04, 0.50, 0.34, 0.13]);
    hFStart = uicontrol(pCfg, 'Style', 'edit', 'BackgroundColor', 'w', ...
        'Units', 'normalized', 'Position', [0.40, 0.51, 0.56, 0.13]);

    uicontrol(pCfg, 'Style', 'text', 'String', 'fStop (Hz):', ...
        'HorizontalAlignment', 'left', 'BackgroundColor', [0.97, 0.97, 0.98], ...
        'Units', 'normalized', 'Position', [0.04, 0.34, 0.34, 0.13]);
    hFStop = uicontrol(pCfg, 'Style', 'edit', 'BackgroundColor', 'w', ...
        'Units', 'normalized', 'Position', [0.40, 0.35, 0.56, 0.13]);

    uicontrol(pCfg, 'Style', 'text', 'String', 'Pts / Dec:', ...
        'HorizontalAlignment', 'left', 'BackgroundColor', [0.97, 0.97, 0.98], ...
        'Units', 'normalized', 'Position', [0.04, 0.18, 0.34, 0.13]);
    hPts = uicontrol(pCfg, 'Style', 'edit', 'BackgroundColor', 'w', ...
        'Units', 'normalized', 'Position', [0.40, 0.19, 0.56, 0.13]);

    uicontrol(pCfg, 'Style', 'text', 'String', 'Amp:', ...
        'HorizontalAlignment', 'left', 'BackgroundColor', [0.97, 0.97, 0.98], ...
        'Units', 'normalized', 'Position', [0.04, 0.02, 0.34, 0.13]);
    hAmp = uicontrol(pCfg, 'Style', 'edit', 'BackgroundColor', 'w', ...
        'Units', 'normalized', 'Position', [0.40, 0.03, 0.56, 0.13]);

    % --- 3. 启停控制区 ---
    pRun = uipanel(leftPanel, 'Title', '3. Run Control', ...
        'FontWeight', 'bold', 'BackgroundColor', [0.97, 0.97, 0.98], ...
        'Units', 'normalized', 'Position', [0.04, 0.30, 0.92, 0.15]);

    hBtnStart = uicontrol(pRun, 'Style', 'pushbutton', 'String', 'Start Sweep', ...
        'FontWeight', 'bold', 'BackgroundColor', [0.16, 0.55, 0.30], 'ForegroundColor', 'w', ...
        'Units', 'normalized', 'Position', [0.04, 0.52, 0.44, 0.38], ...
        'Callback', @on_start_sweep);
    hBtnStop = uicontrol(pRun, 'Style', 'pushbutton', 'String', 'Stop (S)', ...
        'FontWeight', 'bold', 'BackgroundColor', [0.78, 0.18, 0.18], 'ForegroundColor', 'w', ...
        'Units', 'normalized', 'Position', [0.52, 0.52, 0.44, 0.38], ...
        'Callback', @on_stop_sweep);
    hBtnDemo = uicontrol(pRun, 'Style', 'pushbutton', 'String', 'Offline Demo', ...
        'Units', 'normalized', 'Position', [0.04, 0.08, 0.56, 0.34], ...
        'Callback', @on_offline_demo);
    uicontrol(pRun, 'Style', 'pushbutton', 'String', 'Help (?)', ...
        'FontWeight', 'bold', ...
        'Units', 'normalized', 'Position', [0.64, 0.08, 0.32, 0.34], ...
        'Callback', @on_show_help);

    % --- 4. 手动保存区（绝不自动写盘） ---
    pSave = uipanel(leftPanel, 'Title', '4. Manual Save (No Auto-Save)', ...
        'FontWeight', 'bold', 'BackgroundColor', [0.97, 0.97, 0.98], ...
        'Units', 'normalized', 'Position', [0.04, 0.17, 0.92, 0.11]);

    hBtnSaveData = uicontrol(pSave, 'Style', 'pushbutton', 'String', 'Save Data (.mat/.csv)', ...
        'Enable', 'off', ...
        'Units', 'normalized', 'Position', [0.04, 0.16, 0.45, 0.68], ...
        'Callback', @on_save_data);
    hBtnSavePng = uicontrol(pSave, 'Style', 'pushbutton', 'String', 'Save PNG', ...
        'Enable', 'off', ...
        'Units', 'normalized', 'Position', [0.51, 0.16, 0.45, 0.68], ...
        'Callback', @on_save_png);

    % --- 5. 状态与裕度摘要区 ---
    pStat = uipanel(leftPanel, 'Title', '5. Status & Margins', ...
        'FontWeight', 'bold', 'BackgroundColor', [0.97, 0.97, 0.98], ...
        'Units', 'normalized', 'Position', [0.04, 0.015, 0.92, 0.14]);

    hStatusBox = uicontrol(pStat, 'Style', 'edit', 'Max', 10, 'Min', 0, ...
        'Enable', 'inactive', 'HorizontalAlignment', 'left', ...
        'FontName', 'Consolas', 'FontSize', 8.5, 'BackgroundColor', 'w', ...
        'String', {'Ready. Select preset and click Ping or Start Sweep.'}, ...
        'Units', 'normalized', 'Position', [0.03, 0.06, 0.94, 0.88]);

    % ==================== 右侧双子图 Bode 区域 ====================
    axMag = axes('Parent', fig, 'Units', 'normalized', 'Position', [0.33, 0.54, 0.64, 0.39]);
    grid(axMag, 'on'); set(axMag, 'XScale', 'log', 'XMinorGrid', 'on', 'YMinorGrid', 'on', 'Box', 'on');
    ylabel(axMag, 'Magnitude (dB)', 'FontWeight', 'bold');
    title(axMag, 'SFRA Bode Plot (Idle)', 'Interpreter', 'none', 'FontWeight', 'bold');

    axPh = axes('Parent', fig, 'Units', 'normalized', 'Position', [0.33, 0.09, 0.64, 0.39]);
    grid(axPh, 'on'); set(axPh, 'XScale', 'log', 'XMinorGrid', 'on', 'YMinorGrid', 'on', 'Box', 'on');
    xlabel(axPh, 'Frequency (Hz)', 'FontWeight', 'bold');
    ylabel(axPh, 'Phase (deg)', 'FontWeight', 'bold');
    linkaxes([axMag, axPh], 'x');

    % 初始化串口下拉框与默认预设显示
    on_refresh_ports();
    apply_cfg_to_ui(app.cfg);

    % ==================== 内部回调函数 ====================
    function on_refresh_ports(~, ~)
        try
            ports = cellstr(serialportlist('available'));
        catch
            ports = {};
        end
        if isempty(ports)
            ports = {'(No Port)'};
        end
        set(hPort, 'String', ports, 'Value', 1);
    end

    function on_preset_changed(~, ~)
        idx = get(hPreset, 'Value');
        app.cfg = sfra_presets(presetKeys{idx});
        apply_cfg_to_ui(app.cfg);
        set_status({sprintf('Loaded preset: %s (%s)', app.cfg.presetName, app.cfg.measureType), ...
                    sprintf('fs = %.0f Hz, Range = [%.1f, %.1f] Hz, Amp = %.4g', ...
                    app.cfg.fs, app.cfg.fStart, app.cfg.fStop, app.cfg.amp)});
    end

    function on_ping_dsp(~, ~)
        if app.running
            return;
        end
        portName = get_selected_port();
        if isempty(portName)
            set(hConnLabel, 'String', 'Link: No COM port available', 'ForegroundColor', [0.8, 0.1, 0.1]);
            return;
        end
        baud = str2double(get(hBaud, 'String'));
        if isnan(baud) || baud <= 0
            set(hConnLabel, 'String', 'Link: Invalid baud rate', 'ForegroundColor', [0.8, 0.1, 0.1]);
            return;
        end

        set(hConnLabel, 'String', ['Link: Pinging ' portName '...'], 'ForegroundColor', [0.2, 0.2, 0.7]);
        drawnow;
        spTmp = [];
        try
            spTmp = sfra_comm('open', portName, baud);
            ok = sfra_comm('ping', spTmp);
            sfra_comm('close', spTmp);
            if ok
                set(hConnLabel, 'String', ['Link: Connected (' portName ' OK,SFRA)'], ...
                    'ForegroundColor', [0.1, 0.55, 0.2]);
                set_status({['Ping OK on ' portName ' -> DSP replied OK,SFRA.']});
            else
                set(hConnLabel, 'String', ['Link: No response on ' portName], ...
                    'ForegroundColor', [0.8, 0.1, 0.1]);
                set_status({['Ping failed on ' portName '. Check GPIO35/36 & SFRA_ENABLE.']});
            end
        catch ME
            sfra_comm('close', spTmp);
            set(hConnLabel, 'String', 'Link: Open port error', 'ForegroundColor', [0.8, 0.1, 0.1]);
            set_status({['Serial error: ' ME.message]});
        end
    end

    function on_start_sweep(~, ~)
        if app.running
            return;
        end
        portName = get_selected_port();
        if isempty(portName)
            set_status({'Error: No COM port selected. Click Refresh after plugging USB-TTL.'});
            return;
        end
        [okCfg, cfg, errMsg] = read_cfg_from_ui();
        if ~okCfg
            set_status({['Invalid parameter: ' errMsg]});
            return;
        end

        try
            plan = sfra_plan_freqs(cfg);
        catch ME
            set_status({['Plan error: ' ME.message]});
            return;
        end

        set_controls_running(true);
        app.running       = true;
        app.stopRequested = false;
        nPts = numel(plan.freq_Hz);

        raw = struct('XI', nan(nPts, 1), 'XQ', nan(nPts, 1), ...
                     'YI', nan(nPts, 1), 'YQ', nan(nPts, 1), ...
                     'retries', zeros(nPts, 1));
        [hLiveMag, hLivePh] = reset_live_axes(plan, cfg);

        try
            set_status({sprintf('Opening %s @ %d bps...', portName, cfg.baudRate)});
            drawnow;
            app.sp = sfra_comm('open', portName, cfg.baudRate);
            cleanupSp = onCleanup(@() close_active_serial()); %#ok<NASGU>

            if ~sfra_comm('ping', app.sp)
                error('sfra_gui:PingFailed', 'No "OK,SFRA" response from DSP.');
            end
            set(hConnLabel, 'String', ['Link: Sweeping on ' portName], 'ForegroundColor', [0.1, 0.55, 0.2]);

            nDone = 0;
            tStart = tic;
            for k = 1:nPts
                if app.stopRequested || ~isvalid(fig)
                    break;
                end

                pt = sfra_comm('measure', app.sp, plan.id(k), plan.k1(k), plan.k2(k), ...
                    plan.amp(k), plan.settleN(k), plan.measN(k), plan.timeoutSec(k), cfg.maxRetries);

                raw.XI(k)      = pt.XI;
                raw.XQ(k)      = pt.XQ;
                raw.YI(k)      = pt.YI;
                raw.YQ(k)      = pt.YQ;
                raw.retries(k) = pt.retries;
                nDone = k;

                update_live_plot_and_status(hLiveMag, hLivePh, plan, raw, cfg, k, nPts);
                drawnow;
            end

            sfra_comm('stop', app.sp);
            close_active_serial();

            if nDone >= 2 && isvalid(fig)
                [subPlan, subRaw] = slice_completed(plan, raw, nDone);
                res = sfra_postprocess(subPlan, subRaw, cfg);
                app.lastCfg  = cfg;
                app.lastPlan = subPlan;
                app.lastRaw  = subRaw;
                app.lastRes  = res;

                render_final_bode(res, cfg, []);
                show_summary(res, cfg, nDone, nPts, toc(tStart), app.stopRequested);
                set([hBtnSaveData, hBtnSavePng], 'Enable', 'on');
            elseif isvalid(fig)
                set_status({'Sweep stopped before enough points were collected.'});
            end
        catch ME
            close_active_serial();
            if isvalid(fig)
                set(hConnLabel, 'String', 'Link: Error / Stopped', 'ForegroundColor', [0.8, 0.1, 0.1]);
                set_status({['Sweep aborted: ' ME.message]});
            end
        end

        app.running = false;
        if isvalid(fig)
            set_controls_running(false);
        end
    end

    function on_stop_sweep(~, ~)
        app.stopRequested = true;
        if ~isempty(app.sp) && isvalid(app.sp)
            try
                sfra_comm('stop', app.sp);
            catch
            end
        end
        set_status({'STOP requested -> "S" sent to DSP.'});
    end

    function on_offline_demo(~, ~)
        % 无需硬件，按当前参数用单精度 F28335 旋转内核实时演示一阶低通扫频与手动保存
        if app.running
            return;
        end
        [okCfg, cfg, errMsg] = read_cfg_from_ui();
        if ~okCfg
            set_status({['Invalid parameter: ' errMsg]});
            return;
        end

        try
            plan = sfra_plan_freqs(cfg);
        catch ME
            set_status({['Plan error: ' ME.message]});
            return;
        end

        set_controls_running(true);
        app.running       = true;
        app.stopRequested = false;
        nPts = numel(plan.freq_Hz);
        raw = struct('XI', nan(nPts, 1), 'XQ', nan(nPts, 1), ...
                     'YI', nan(nPts, 1), 'YQ', nan(nPts, 1), ...
                     'retries', zeros(nPts, 1));
        [hLiveMag, hLivePh] = reset_live_axes(plan, cfg);

        % 按当前采样率构造 fc = 0.01*fs 的离散一阶低通（50 kHz 下 fc ~ 500 Hz）
        aLpf = 1 - exp(-2 * pi * 0.01);
        tStart = tic;
        nDone = 0;

        for k = 1:nPts
            if app.stopRequested || ~isvalid(fig)
                break;
            end
            [xi, xq, yi, yq] = sim_single_point_lpf( ...
                plan.k1(k), plan.k2(k), plan.amp(k), plan.settleN(k), plan.measN(k), aLpf);
            raw.XI(k) = xi; raw.XQ(k) = xq; raw.YI(k) = yi; raw.YQ(k) = yq;
            nDone = k;

            update_live_plot_and_status(hLiveMag, hLivePh, plan, raw, cfg, k, nPts);
            drawnow;
        end

        if nDone >= 2 && isvalid(fig)
            [subPlan, subRaw] = slice_completed(plan, raw, nDone);
            demoCfg = cfg;
            demoCfg.titleEn = sprintf('Offline Demo LPF (fc = %.1f Hz, fs = %.0f Hz)', 0.01 * cfg.fs, cfg.fs);
            demoCfg.measureType = 'plant';
            res = sfra_postprocess(subPlan, subRaw, demoCfg);

            zInv = exp(-1i * 2 * pi * subPlan.freq_Hz / cfg.fs);
            Htrue = aLpf ./ (1 - (1 - aLpf) * zInv);
            refModel = struct('freq_Hz', subPlan.freq_Hz, ...
                'mag_dB', 20 * log10(abs(Htrue)), ...
                'phase_deg', unwrap(angle(Htrue)) * (180 / pi), ...
                'label', 'Analytical LPF');

            app.lastCfg  = demoCfg;
            app.lastPlan = subPlan;
            app.lastRaw  = subRaw;
            app.lastRes  = res;

            render_final_bode(res, demoCfg, refModel);
            show_summary(res, demoCfg, nDone, nPts, toc(tStart), app.stopRequested);
            set([hBtnSaveData, hBtnSavePng], 'Enable', 'on');
        end

        app.running = false;
        if isvalid(fig)
            set_controls_running(false);
        end
    end

    function on_save_data(~, ~)
        if isempty(app.lastRes)
            return;
        end
        resultsDir = ensure_results_dir();
        stamp = datestr(now, 'yyyymmdd_HHMMSS');
        defaultName = fullfile(resultsDir, sprintf('sfra_%s_%s.mat', char(app.lastCfg.presetName), stamp));

        [fileName, pathName, filterIdx] = uiputfile( ...
            {'*.mat', 'MAT + CSV Data (*.mat, *.csv)'; ...
             '*.csv', 'CSV Table Only (*.csv)'}, ...
            'Save SFRA Data', defaultName);
        if isequal(fileName, 0)
            return;
        end

        [fDir, fBase, ~] = fileparts(fullfile(pathName, fileName));
        cfg  = app.lastCfg;
        plan = app.lastPlan;
        raw  = app.lastRaw;
        res  = app.lastRes;

        tbl = table(res.freq_Hz, res.mag_dB, res.phase_deg, ...
            res.XI, res.XQ, res.YI, res.YQ, res.X_amp, res.Y_amp, ...
            'VariableNames', {'freq_Hz', 'mag_dB', 'phase_deg', ...
                              'XI', 'XQ', 'YI', 'YQ', 'X_amp', 'Y_amp'});

        if filterIdx == 1
            matPath = fullfile(fDir, [fBase '.mat']);
            csvPath = fullfile(fDir, [fBase '.csv']);
            save(matPath, 'cfg', 'plan', 'raw', 'res');
            writetable(tbl, csvPath);
            set_status({'Manual save completed:', ['MAT: ' matPath], ['CSV: ' csvPath]});
        else
            csvPath = fullfile(fDir, [fBase '.csv']);
            writetable(tbl, csvPath);
            set_status({'Manual save completed:', ['CSV: ' csvPath]});
        end
    end

    function on_save_png(~, ~)
        if isempty(app.lastRes)
            return;
        end
        resultsDir = ensure_results_dir();
        stamp = datestr(now, 'yyyymmdd_HHMMSS');
        defaultName = fullfile(resultsDir, sprintf('sfra_%s_%s.png', char(app.lastCfg.presetName), stamp));

        [fileName, pathName] = uiputfile({'*.png', 'PNG Image (*.png)'}, 'Save Clean Bode Figure', defaultName);
        if isequal(fileName, 0)
            return;
        end

        pngPath = fullfile(pathName, fileName);
        % 借用隐藏独立图窗导出纯净 Bode 图（不含左侧控制面板与按钮）
        opts = struct('showSaveButtons', false, 'visible', 'off');
        figExp = sfra_plot_bode(app.lastRes, app.lastCfg, [], opts);
        cleanupExp = onCleanup(@() delete_if_valid(figExp)); %#ok<NASGU>
        drawnow;
        print(figExp, pngPath, '-dpng', '-r200');
        set_status({'Manual PNG export completed:', ['PNG: ' pngPath]});
    end

    function on_show_help(~, ~)
        % 打开或置顶中文参数说明弹窗（可滚动阅读，不阻塞主界面）
        if ~isempty(app.helpFig) && isvalid(app.helpFig)
            figure(app.helpFig);
            return;
        end

        hw = 720; hh = 620;
        hx = max(60, round((scr(3) - hw) / 2));
        hy = max(60, round((scr(4) - hh) / 2));

        app.helpFig = figure('Name', 'SFRA 上位机参数与界面说明', ...
            'NumberTitle', 'off', 'Color', [0.97, 0.97, 0.98], ...
            'MenuBar', 'none', 'ToolBar', 'none', ...
            'Position', [hx, hy, hw, hh]);

        helpLines = { ...
            '================ 1. Serial (SCI-A) 串口连接区 ================'; ...
            '• Port     : 选择连接 F28335 SCI-A（GPIO35 TX / GPIO36 RX）的 COM 口。'; ...
            '             高压实测务必使用电气隔离 USB-TTL 模块，插拔后点 Refresh 刷新。'; ...
            '• Baud     : 串口波特率（bps），默认 115200，须与 APP/sfra.c 中 Config.BaudRate 一致。'; ...
            '• Refresh  : 重新扫描电脑当前可用的串口列表。'; ...
            '• Ping     : 向 DSP 发送握手指令 "P"，收到 "OK,SFRA" 说明链路与后台轮询正常。'; ...
            ''; ...
            '================ 2. Sweep Parameters 扫频参数区 ================'; ...
            '• Preset   : 6 套内置环路预设模板，切换后自动填充以下参数：'; ...
            '             - self_lpf   : 无功率一阶低通自环校验 (fs=50 kHz)'; ...
            '             - boost_gid  : Boost 对象 G_id(s)=I_L/D (fs=50 kHz)'; ...
            '             - boost_ti   : Boost 电流内环开环增益 T_i(s) (fs=50 kHz)'; ...
            '             - boost_tv75 : Boost V_75 电压中环开环增益 T_v75(s) (fs=5 kHz)'; ...
            '             - inv_ti     : 逆变电流内环开环增益 T_i_inv(s) (fs=50 kHz，50Hz 20ms对齐)'; ...
            '             - inv_tv     : 逆变电压外环开环增益 T_v_inv(s) (fs=50 kHz，50Hz 20ms对齐)'; ...
            '• fs (Hz)  : 【关键】SFRA 探针实际执行频率（控制频率，不是 PWM 开关频率！）。'; ...
            '             本工程 Boost 电流环/逆变环填 50000；Boost V_75 中环(10分频)填 5000。'; ...
            '             若填成开关频率 150000，Bode 图横坐标频率会整体错位 3 倍。'; ...
            '• fStart   : 扫频起始频率（Hz），须 > 0 且 < fStop。'; ...
            '• fStop    : 扫频截止频率（Hz），受奈奎斯特采样定理限制，必须满足 fStop < 0.49 * fs。'; ...
            '             例：fs=50000 时上限 < 24500 Hz，工程常用 5000 ~ 15000 Hz。'; ...
            '• Pts / Dec: 每十倍频（如 10→100 Hz）的扫频点数，推荐 15 ~ 25（越大曲线越密、耗时越长）。'; ...
            '• Amp      : 注入正弦扰动的峰值幅值，单位与注入点物理量一致：'; ...
            '             - 占空比(boost_gid): 0.005 ~ 0.02'; ...
            '             - 电流环(boost_ti/inv_ti): 0.05 ~ 0.3 A'; ...
            '             - V_75 中环(boost_tv75): 0.5 ~ 2.0 V'; ...
            '             - 逆变外环(inv_tv): 3 ~ 8 V'; ...
            '             DSP 端 sfra_controller.Config.MaxAmp 会执行最终安全硬限幅。'; ...
            ''; ...
            '================ 3. Run Control 启停控制区 ================'; ...
            '• Start Sweep : 联机扫频。自动先 Ping 握手，再逐频点测量并实时绘制右侧 Bode 图。'; ...
            '• Stop (S)    : 急停按钮。立即向 DSP 发送 "S" 撤销扰动；已测完频点仍保留可保存。'; ...
            '• Offline Demo: 无硬件离线演示。按当前界面参数在本地模拟 F28335 单精度内核跑一阶低通。'; ...
            '• Help (?)    : 打开本说明窗口。'; ...
            ''; ...
            '================ 4. Manual Save 手动保存区 ================'; ...
            '• 本上位机绝不自动写盘，扫频满意后再点击按钮保存：'; ...
            '  - Save Data (.mat/.csv) : 弹窗选择路径导出 .mat（附带同名 .csv）或仅导出 .csv。'; ...
            '  - Save PNG              : 导出 200 DPI 纯净双子图 Bode 图片（不含左侧控制面板）。'; ...
            ''; ...
            '================ 5. Status & Margins 状态与裕度区 ================'; ...
            '• 扫频中实时显示进度与当前频点幅相；结束后汇总开环稳定裕度：'; ...
            '  - fc   : 0 dB 幅值穿越频率（Hz），反映环路响应带宽。'; ...
            '  - PM   : 相位裕度（deg，180 + phase@fc），工程通常要求 >= 45 ~ 60 deg。'; ...
            '  - f180 : -180 deg 相位穿越频率（Hz）。'; ...
            '  - GM   : 增益裕度（dB，-mag@f180），工程通常要求 >= 6 ~ 10 dB。'; ...
            '  - WARN: clipped : 激励可能触及限幅器发生削波失真，建议调小 Amp 后重测。' ...
        };

        uicontrol(app.helpFig, 'Style', 'edit', 'Max', 100, 'Min', 0, ...
            'Enable', 'inactive', 'HorizontalAlignment', 'left', ...
            'FontName', 'Microsoft YaHei UI', 'FontSize', 9.5, 'BackgroundColor', 'w', ...
            'String', helpLines, ...
            'Units', 'normalized', 'Position', [0.03, 0.11, 0.94, 0.86]);

        uicontrol(app.helpFig, 'Style', 'pushbutton', 'String', '关闭 (Close)', ...
            'FontSize', 10, ...
            'Units', 'normalized', 'Position', [0.40, 0.025, 0.20, 0.06], ...
            'Callback', @(~, ~) delete_if_valid(app.helpFig));
    end

    function on_close_window(~, ~)
        app.stopRequested = true;
        close_active_serial();
        delete_if_valid(app.helpFig);
        delete(fig);
        if app.exitOnClose
            quit;
        end
    end

    % ==================== UI 与绘图辅助函数 ====================
    function apply_cfg_to_ui(cfg)
        set(hBaud,   'String', num2str(cfg.baudRate));
        set(hFs,     'String', num2str(cfg.fs));
        set(hFStart, 'String', num2str(cfg.fStart));
        set(hFStop,  'String', num2str(cfg.fStop));
        set(hPts,    'String', num2str(cfg.ptsPerDec));
        set(hAmp,    'String', num2str(cfg.amp));
    end

    function [ok, cfg, errMsg] = read_cfg_from_ui()
        ok = false; errMsg = '';
        cfg = app.cfg;
        baud   = str2double(get(hBaud, 'String'));
        fs     = str2double(get(hFs, 'String'));
        fStart = str2double(get(hFStart, 'String'));
        fStop  = str2double(get(hFStop, 'String'));
        pts    = str2double(get(hPts, 'String'));
        amp    = str2double(get(hAmp, 'String'));

        if any(isnan([baud, fs, fStart, fStop, pts, amp]))
            errMsg = 'All numeric fields must be valid numbers.';
            return;
        end
        if baud <= 0 || fs <= 0 || fStart <= 0 || fStop <= fStart || pts < 2 || amp < 0
            errMsg = 'Check ranges: fs > 0, 0 < fStart < fStop, pts >= 2, amp >= 0.';
            return;
        end
        cfg.baudRate  = baud;
        cfg.fs        = fs;
        cfg.fStart    = fStart;
        cfg.fStop     = fStop;
        cfg.ptsPerDec = round(pts);
        cfg.amp       = amp;
        ok = true;
    end

    function portName = get_selected_port()
        items = get(hPort, 'String');
        if ischar(items)
            items = {items};
        end
        val = items{get(hPort, 'Value')};
        if strcmp(val, '(No Port)')
            portName = '';
        else
            portName = val;
        end
    end

    function set_controls_running(isRun)
        state = 'on';
        if isRun
            state = 'off';
        end
        set([hPort, hBtnRefresh, hBaud, hBtnPing, hPreset, ...
             hFs, hFStart, hFStop, hPts, hAmp, hBtnStart, hBtnDemo], 'Enable', state);
        if isRun
            set([hBtnSaveData, hBtnSavePng], 'Enable', 'off');
        end
    end

    function set_status(lines)
        if isvalid(hStatusBox)
            set(hStatusBox, 'String', lines);
        end
    end

    function close_active_serial()
        if ~isempty(app.sp)
            sfra_comm('close', app.sp);
            app.sp = [];
        end
    end

    function [hMag, hPh] = reset_live_axes(plan, cfg)
        cla(axMag); hold(axMag, 'on'); grid(axMag, 'on');
        set(axMag, 'XScale', 'log', 'XMinorGrid', 'on', 'YMinorGrid', 'on', 'Box', 'on');
        hMag = semilogx(axMag, NaN, NaN, '-o', 'LineWidth', 1.5, 'MarkerSize', 4.5, ...
            'Color', [0.00, 0.45, 0.74]);
        yline(axMag, 0, ':', 'Color', [0.35, 0.35, 0.35]);
        xlim(axMag, [plan.freq_Hz(1) * 0.9, plan.freq_Hz(end) * 1.1]);
        ylabel(axMag, 'Magnitude (dB)', 'FontWeight', 'bold');
        title(axMag, ['Sweeping: ' char(cfg.titleEn)], 'Interpreter', 'none', 'FontWeight', 'bold');

        cla(axPh); hold(axPh, 'on'); grid(axPh, 'on');
        set(axPh, 'XScale', 'log', 'XMinorGrid', 'on', 'YMinorGrid', 'on', 'Box', 'on');
        hPh = semilogx(axPh, NaN, NaN, '-o', 'LineWidth', 1.5, 'MarkerSize', 4.5, ...
            'Color', [0.00, 0.45, 0.74]);
        yline(axPh, -180, ':', 'Color', [0.64, 0.08, 0.18]);
        xlabel(axPh, 'Frequency (Hz)', 'FontWeight', 'bold');
        ylabel(axPh, 'Phase (deg)', 'FontWeight', 'bold');
        linkaxes([axMag, axPh], 'x');
    end

    function update_live_plot_and_status(hMag, hPh, plan, raw, cfg, k, nPts)
        Xsub = raw.XI(1:k) - 1i * raw.XQ(1:k);
        Ysub = raw.YI(1:k) - 1i * raw.YQ(1:k);
        Hsub = Ysub ./ Xsub;
        mags = 20 * log10(abs(Hsub));
        phs  = unwrap(angle(Hsub)) * (180 / pi);
        set(hMag, 'XData', plan.freq_Hz(1:k), 'YData', mags);
        set(hPh,  'XData', plan.freq_Hz(1:k), 'YData', phs);

        set_status({sprintf('Progress: %d / %d (%.0f%%)', k, nPts, 100 * k / nPts), ...
                    sprintf('Freq = %.2f Hz | Mag = %.2f dB | Phase = %.1f deg', ...
                    plan.freq_Hz(k), mags(end), phs(end)), ...
                    sprintf('Preset: %s (click Stop to abort)', cfg.presetName)});
    end

    function render_final_bode(res, cfg, refModel)
        cla(axMag); hold(axMag, 'on'); grid(axMag, 'on');
        set(axMag, 'XScale', 'log', 'XMinorGrid', 'on', 'YMinorGrid', 'on', 'Box', 'on');
        semilogx(axMag, res.freq_Hz, res.mag_dB, '-o', 'LineWidth', 1.6, 'MarkerSize', 4.5, ...
            'Color', [0.00, 0.45, 0.74], 'DisplayName', 'Measured SFRA');
        if any(res.clipMask)
            semilogx(axMag, res.freq_Hz(res.clipMask), res.mag_dB(res.clipMask), 'rx', ...
                'LineWidth', 1.6, 'MarkerSize', 8, 'DisplayName', 'Clipping Warning');
        end
        if ~isempty(refModel)
            semilogx(axMag, refModel.freq_Hz, refModel.mag_dB, '--', 'LineWidth', 1.5, ...
                'Color', [0.85, 0.33, 0.10], 'DisplayName', refModel.label);
        end
        yline(axMag, 0, ':', 'Color', [0.35, 0.35, 0.35], 'HandleVisibility', 'off');
        if strcmpi(char(cfg.measureType), 'open_loop') && ~isnan(res.fc_Hz)
            xline(axMag, res.fc_Hz, '--', 'Color', [0.15, 0.60, 0.25], 'HandleVisibility', 'off');
        end
        ylabel(axMag, 'Magnitude (dB)', 'FontWeight', 'bold');
        title(axMag, char(cfg.titleEn), 'Interpreter', 'none', 'FontWeight', 'bold');
        legend(axMag, 'Location', 'southwest', 'Interpreter', 'none');

        cla(axPh); hold(axPh, 'on'); grid(axPh, 'on');
        set(axPh, 'XScale', 'log', 'XMinorGrid', 'on', 'YMinorGrid', 'on', 'Box', 'on');
        semilogx(axPh, res.freq_Hz, res.phase_deg, '-o', 'LineWidth', 1.6, 'MarkerSize', 4.5, ...
            'Color', [0.00, 0.45, 0.74], 'DisplayName', 'Measured SFRA');
        if any(res.clipMask)
            semilogx(axPh, res.freq_Hz(res.clipMask), res.phase_deg(res.clipMask), 'rx', ...
                'LineWidth', 1.6, 'MarkerSize', 8, 'DisplayName', 'Clipping Warning');
        end
        if ~isempty(refModel)
            semilogx(axPh, refModel.freq_Hz, refModel.phase_deg, '--', 'LineWidth', 1.5, ...
                'Color', [0.85, 0.33, 0.10], 'DisplayName', refModel.label);
        end
        yline(axPh, -180, ':', 'Color', [0.64, 0.08, 0.18], 'HandleVisibility', 'off');
        if strcmpi(char(cfg.measureType), 'open_loop') && ~isnan(res.fc_Hz)
            xline(axPh, res.fc_Hz, '--', 'Color', [0.15, 0.60, 0.25], 'HandleVisibility', 'off');
        end
        xlabel(axPh, 'Frequency (Hz)', 'FontWeight', 'bold');
        ylabel(axPh, 'Phase (deg)', 'FontWeight', 'bold');
        legend(axPh, 'Location', 'southwest', 'Interpreter', 'none');
        xlim(axMag, [min(res.freq_Hz) * 0.9, max(res.freq_Hz) * 1.1]);
        linkaxes([axMag, axPh], 'x');
    end

    function show_summary(res, cfg, nDone, nPts, elapsedSec, wasStopped)
        hdr = sprintf('Done: %d/%d pts in %.1f s (Not saved yet)', nDone, nPts, elapsedSec);
        if wasStopped
            hdr = sprintf('Stopped: %d/%d pts in %.1f s', nDone, nPts, elapsedSec);
        end
        lines = {hdr};
        if strcmpi(char(cfg.measureType), 'open_loop')
            lines{end + 1} = sprintf('fc = %.1f Hz | PM = %.1f deg', res.fc_Hz, res.PM_deg);
            lines{end + 1} = sprintf('f180 = %.1f Hz | GM = %.2f dB', res.f180_Hz, res.GM_dB);
        end
        if any(res.clipMask)
            lines{end + 1} = sprintf('WARN: %d pts may be clipped!', sum(res.clipMask));
        end
        lines{end + 1} = 'Use Save Data / Save PNG buttons to export.';
        set_status(lines);
    end
end

function [subPlan, subRaw] = slice_completed(plan, raw, nDone)
% 截取已完成的前 nDone 个频点数据，支持中途停机仍可分析与保存。
    subPlan = plan;
    fields = {'id', 'freq_Hz', 'dTheta', 'k1', 'k2', 'amp', 'settleN', 'measN', 'timeoutSec'};
    for i = 1:numel(fields)
        subPlan.(fields{i}) = plan.(fields{i})(1:nDone);
    end
    subRaw = struct('XI', raw.XI(1:nDone), 'XQ', raw.XQ(1:nDone), ...
                    'YI', raw.YI(1:nDone), 'YQ', raw.YQ(1:nDone), ...
                    'retries', raw.retries(1:nDone));
end

function [xi, xq, yi, yq] = sim_single_point_lpf(k1, k2, amp, settleN, measN, aLpf)
% 按 APP/sfra.c 单精度增量旋转内核模拟单个频点的一阶低通响应。
    k1f = single(k1); k2f = single(k2); ampf = single(amp);
    s = single(0.0); c = single(1.0);
    sumXI = single(0.0); sumXQ = single(0.0);
    sumYI = single(0.0); sumYQ = single(0.0);
    yState = 0.0;

    for n = 1:(settleN + measN)
        xInj = double(ampf * s);
        yState = yState + aLpf * (xInj - yState);
        if n > settleN
            xf = single(xInj); yf = single(yState);
            sumXI = sumXI + xf * c; sumXQ = sumXQ + xf * s;
            sumYI = sumYI + yf * c; sumYQ = sumYQ + yf * s;
        end
        sNext = s - k1f * s + k2f * c;
        cNext = c - k1f * c - k2f * s;
        normVal = single(1.5) - single(0.5) * (sNext * sNext + cNext * cNext);
        s = sNext * normVal;
        c = cNext * normVal;
    end

    invN = single(1.0) / single(measN);
    xi = double(sumXI * invN);
    xq = double(sumXQ * invN);
    yi = double(sumYI * invN);
    yq = double(sumYQ * invN);
end

function resultsDir = ensure_results_dir()
% 返回并按需创建默认结果目录 matlab/sfra/results/。
    scriptDir  = fileparts(mfilename('fullpath'));
    resultsDir = fullfile(scriptDir, 'results');
    if ~exist(resultsDir, 'dir')
        mkdir(resultsDir);
    end
end

function delete_if_valid(h)
% 安全销毁临时隐藏导出图窗。
    if ~isempty(h) && isvalid(h)
        delete(h);
    end
end
