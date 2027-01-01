function sfra_gui(exitOnClose)
% SFRA_GUI F28335 SFRA 轻量上位机图形界面（纯基础 MATLAB，零工具箱依赖，自由命名与纯手动保存）。
%
% 命令行直接启动方式（不打开 MATLAB 桌面）:
%   1) 双击或运行: .\sfra\matlab\launch_sfra_gui.bat
%   2) 或终端执行: matlab -nosplash -nodesktop -minimize -r "cd('sfra/matlab'); sfra_gui(true)"
%
% 参数:
%   exitOnClose - 可选逻辑值（默认 false）。设为 true 时，关闭上位机窗口将自动退出后台 MATLAB。
%
% 特点:
%   - Test Connect 按钮用于直观测试串口握手（发送 "P\n" 核对 "OK,SFRA"）；
%   - 无硬编码多套预设：可自由输入 Name 和参数不保存直接扫频，也可点击 Save 存入 user_presets.json；
%   - 不自动保存任何数据或图片；仅在点击 "Save Data" 或 "Save PNG" 按钮后弹出保存对话框。

    if nargin < 1 || isempty(exitOnClose)
        exitOnClose = false;
    end

    modeKeys     = {'plant', 'open_loop', 'closed_loop'};
    modeLabels   = {'plant (G_id / G_vi)', 'open_loop (T: fc/PM/GM)', 'closed_loop (T_cl)'};
    lineSyncKeys = {'none', 'avoid100', 'align50'};
    lineSyncLbls = {'None', 'Avoid 100 Hz', 'Align 50 Hz (20 ms)'};

    % 共享应用状态
    app = struct();
    app.exitOnClose   = logical(exitOnClose);
    app.sp            = [];
    app.running       = false;
    app.stopRequested = false;
    app.cfg           = sfra_presets('default');
    app.lastCfg       = [];
    app.lastPlan      = [];
    app.lastRaw       = [];
    app.lastRes       = [];
    app.helpFig       = [];

    % ==================== 创建主窗口（居中 1200 x 750） ====================
    scr = get(0, 'ScreenSize');
    winW = 1200;
    winH = 750;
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
        'Units', 'normalized', 'Position', [0.012, 0.02, 0.265, 0.96]);

    % --- 1. 串口连接区 ---
    pSerial = uipanel(leftPanel, 'Title', '1. Serial (SCI-A)', ...
        'FontWeight', 'bold', 'BackgroundColor', [0.97, 0.97, 0.98], ...
        'Units', 'normalized', 'Position', [0.04, 0.825, 0.92, 0.16]);

    uicontrol(pSerial, 'Style', 'text', 'String', 'Port:', ...
        'HorizontalAlignment', 'left', 'BackgroundColor', [0.97, 0.97, 0.98], ...
        'Units', 'normalized', 'Position', [0.03, 0.65, 0.18, 0.22]);
    hPort = uicontrol(pSerial, 'Style', 'popupmenu', 'String', {'COM3'}, ...
        'BackgroundColor', 'w', ...
        'Units', 'normalized', 'Position', [0.22, 0.66, 0.40, 0.24]);
    hBtnRefresh = uicontrol(pSerial, 'Style', 'pushbutton', 'String', 'Refresh', ...
        'Units', 'normalized', 'Position', [0.64, 0.65, 0.33, 0.25], ...
        'Callback', @on_refresh_ports);

    uicontrol(pSerial, 'Style', 'text', 'String', 'Baud:', ...
        'HorizontalAlignment', 'left', 'BackgroundColor', [0.97, 0.97, 0.98], ...
        'Units', 'normalized', 'Position', [0.03, 0.34, 0.18, 0.22]);
    hBaud = uicontrol(pSerial, 'Style', 'edit', 'String', '115200', ...
        'BackgroundColor', 'w', ...
        'Units', 'normalized', 'Position', [0.22, 0.35, 0.40, 0.24]);
    hBtnTestConn = uicontrol(pSerial, 'Style', 'pushbutton', 'String', 'Test Connect', ...
        'Units', 'normalized', 'Position', [0.64, 0.34, 0.33, 0.25], ...
        'Callback', @on_test_connect);

    hConnLabel = uicontrol(pSerial, 'Style', 'text', 'String', 'Link: Idle', ...
        'HorizontalAlignment', 'left', 'ForegroundColor', [0.3, 0.3, 0.3], ...
        'BackgroundColor', [0.97, 0.97, 0.98], ...
        'Units', 'normalized', 'Position', [0.03, 0.05, 0.94, 0.22]);

    % --- 2. 扫频参数与自定义预设区 ---
    pCfg = uipanel(leftPanel, 'Title', '2. Sweep Parameters', ...
        'FontWeight', 'bold', 'BackgroundColor', [0.97, 0.97, 0.98], ...
        'Units', 'normalized', 'Position', [0.04, 0.415, 0.92, 0.40]);

    yPos = [0.88, 0.77, 0.66, 0.55, 0.44, 0.33, 0.22, 0.11, 0.01];
    rowH = 0.095;

    uicontrol(pCfg, 'Style', 'text', 'String', 'Saved:', ...
        'HorizontalAlignment', 'left', 'BackgroundColor', [0.97, 0.97, 0.98], ...
        'Units', 'normalized', 'Position', [0.03, yPos(1), 0.27, rowH]);
    hSaved = uicontrol(pCfg, 'Style', 'popupmenu', 'String', {'(Custom / Unsaved)'}, ...
        'BackgroundColor', 'w', ...
        'Units', 'normalized', 'Position', [0.31, yPos(1) + 0.005, 0.45, rowH], ...
        'Callback', @on_saved_selected);
    hBtnDelPreset = uicontrol(pCfg, 'Style', 'pushbutton', 'String', 'Del', ...
        'Enable', 'off', ...
        'Units', 'normalized', 'Position', [0.78, yPos(1), 0.19, rowH], ...
        'Callback', @on_delete_preset);

    uicontrol(pCfg, 'Style', 'text', 'String', 'Name:', ...
        'HorizontalAlignment', 'left', 'BackgroundColor', [0.97, 0.97, 0.98], ...
        'Units', 'normalized', 'Position', [0.03, yPos(2), 0.27, rowH]);
    hName = uicontrol(pCfg, 'Style', 'edit', 'String', 'custom_sweep', ...
        'HorizontalAlignment', 'left', 'BackgroundColor', 'w', ...
        'Units', 'normalized', 'Position', [0.31, yPos(2) + 0.005, 0.45, rowH]);
    hBtnSavePreset = uicontrol(pCfg, 'Style', 'pushbutton', 'String', 'Save', ...
        'Units', 'normalized', 'Position', [0.78, yPos(2), 0.19, rowH], ...
        'Callback', @on_save_preset);

    uicontrol(pCfg, 'Style', 'text', 'String', 'Mode:', ...
        'HorizontalAlignment', 'left', 'BackgroundColor', [0.97, 0.97, 0.98], ...
        'Units', 'normalized', 'Position', [0.03, yPos(3), 0.27, rowH]);
    hMode = uicontrol(pCfg, 'Style', 'popupmenu', 'String', modeLabels, ...
        'BackgroundColor', 'w', ...
        'Units', 'normalized', 'Position', [0.31, yPos(3) + 0.005, 0.66, rowH]);

    uicontrol(pCfg, 'Style', 'text', 'String', 'Line Sync:', ...
        'HorizontalAlignment', 'left', 'BackgroundColor', [0.97, 0.97, 0.98], ...
        'Units', 'normalized', 'Position', [0.03, yPos(4), 0.27, rowH]);
    hLineSync = uicontrol(pCfg, 'Style', 'popupmenu', 'String', lineSyncLbls, ...
        'BackgroundColor', 'w', ...
        'Units', 'normalized', 'Position', [0.31, yPos(4) + 0.005, 0.66, rowH]);

    uicontrol(pCfg, 'Style', 'text', 'String', 'fs (Hz):', ...
        'HorizontalAlignment', 'left', 'BackgroundColor', [0.97, 0.97, 0.98], ...
        'Units', 'normalized', 'Position', [0.03, yPos(5), 0.27, rowH]);
    hFs = uicontrol(pCfg, 'Style', 'edit', 'BackgroundColor', 'w', ...
        'Units', 'normalized', 'Position', [0.31, yPos(5) + 0.005, 0.66, rowH]);

    uicontrol(pCfg, 'Style', 'text', 'String', 'fStart (Hz):', ...
        'HorizontalAlignment', 'left', 'BackgroundColor', [0.97, 0.97, 0.98], ...
        'Units', 'normalized', 'Position', [0.03, yPos(6), 0.27, rowH]);
    hFStart = uicontrol(pCfg, 'Style', 'edit', 'BackgroundColor', 'w', ...
        'Units', 'normalized', 'Position', [0.31, yPos(6) + 0.005, 0.66, rowH]);

    uicontrol(pCfg, 'Style', 'text', 'String', 'fStop (Hz):', ...
        'HorizontalAlignment', 'left', 'BackgroundColor', [0.97, 0.97, 0.98], ...
        'Units', 'normalized', 'Position', [0.03, yPos(7), 0.27, rowH]);
    hFStop = uicontrol(pCfg, 'Style', 'edit', 'BackgroundColor', 'w', ...
        'Units', 'normalized', 'Position', [0.31, yPos(7) + 0.005, 0.66, rowH]);

    uicontrol(pCfg, 'Style', 'text', 'String', 'Pts / Dec:', ...
        'HorizontalAlignment', 'left', 'BackgroundColor', [0.97, 0.97, 0.98], ...
        'Units', 'normalized', 'Position', [0.03, yPos(8), 0.27, rowH]);
    hPts = uicontrol(pCfg, 'Style', 'edit', 'BackgroundColor', 'w', ...
        'Units', 'normalized', 'Position', [0.31, yPos(8) + 0.005, 0.66, rowH]);

    uicontrol(pCfg, 'Style', 'text', 'String', 'Amp:', ...
        'HorizontalAlignment', 'left', 'BackgroundColor', [0.97, 0.97, 0.98], ...
        'Units', 'normalized', 'Position', [0.03, yPos(9), 0.27, rowH]);
    hAmp = uicontrol(pCfg, 'Style', 'edit', 'BackgroundColor', 'w', ...
        'Units', 'normalized', 'Position', [0.31, yPos(9) + 0.005, 0.66, rowH]);

    % --- 3. 启停控制区 ---
    pRun = uipanel(leftPanel, 'Title', '3. Run Control', ...
        'FontWeight', 'bold', 'BackgroundColor', [0.97, 0.97, 0.98], ...
        'Units', 'normalized', 'Position', [0.04, 0.265, 0.92, 0.14]);

    hBtnStart = uicontrol(pRun, 'Style', 'pushbutton', 'String', 'Start Sweep', ...
        'FontWeight', 'bold', 'BackgroundColor', [0.16, 0.55, 0.30], 'ForegroundColor', 'w', ...
        'Units', 'normalized', 'Position', [0.04, 0.52, 0.44, 0.39], ...
        'Callback', @on_start_sweep);
    hBtnStop = uicontrol(pRun, 'Style', 'pushbutton', 'String', 'Stop (S)', ...
        'FontWeight', 'bold', 'BackgroundColor', [0.78, 0.18, 0.18], 'ForegroundColor', 'w', ...
        'Units', 'normalized', 'Position', [0.52, 0.52, 0.44, 0.39], ...
        'Callback', @on_stop_sweep);
    hBtnDemo = uicontrol(pRun, 'Style', 'pushbutton', 'String', 'Offline Demo', ...
        'Units', 'normalized', 'Position', [0.04, 0.08, 0.56, 0.35], ...
        'Callback', @on_offline_demo);
    uicontrol(pRun, 'Style', 'pushbutton', 'String', 'Help (?)', ...
        'FontWeight', 'bold', ...
        'Units', 'normalized', 'Position', [0.64, 0.08, 0.32, 0.35], ...
        'Callback', @on_show_help);

    % --- 4. 手动保存区（绝不自动写盘） ---
    pSave = uipanel(leftPanel, 'Title', '4. Manual Save (No Auto-Save)', ...
        'FontWeight', 'bold', 'BackgroundColor', [0.97, 0.97, 0.98], ...
        'Units', 'normalized', 'Position', [0.04, 0.155, 0.92, 0.10]);

    hBtnSaveData = uicontrol(pSave, 'Style', 'pushbutton', 'String', 'Save Data (.mat/.csv)', ...
        'Enable', 'off', ...
        'Units', 'normalized', 'Position', [0.04, 0.15, 0.45, 0.70], ...
        'Callback', @on_save_data);
    hBtnSavePng = uicontrol(pSave, 'Style', 'pushbutton', 'String', 'Save PNG', ...
        'Enable', 'off', ...
        'Units', 'normalized', 'Position', [0.51, 0.15, 0.45, 0.70], ...
        'Callback', @on_save_png);

    % --- 5. 状态与裕度摘要区 ---
    pStat = uipanel(leftPanel, 'Title', '5. Status & Margins', ...
        'FontWeight', 'bold', 'BackgroundColor', [0.97, 0.97, 0.98], ...
        'Units', 'normalized', 'Position', [0.04, 0.015, 0.92, 0.13]);

    hStatusBox = uicontrol(pStat, 'Style', 'edit', 'Max', 10, 'Min', 0, ...
        'Enable', 'inactive', 'HorizontalAlignment', 'left', ...
        'FontName', 'Consolas', 'FontSize', 8.5, 'BackgroundColor', 'w', ...
        'String', {'Ready. Edit Name/params (Save optional), click Test Connect or Start Sweep.'}, ...
        'Units', 'normalized', 'Position', [0.03, 0.06, 0.94, 0.88]);

    % ==================== 右侧双子图 Bode 区域 ====================
    axMag = axes('Parent', fig, 'Units', 'normalized', 'Position', [0.335, 0.54, 0.635, 0.39]);
    grid(axMag, 'on'); set(axMag, 'XScale', 'log', 'XMinorGrid', 'on', 'YMinorGrid', 'on', 'Box', 'on');
    ylabel(axMag, 'Magnitude (dB)', 'FontWeight', 'bold');
    title(axMag, 'SFRA Bode Plot (Idle)', 'Interpreter', 'none', 'FontWeight', 'bold');

    axPh = axes('Parent', fig, 'Units', 'normalized', 'Position', [0.335, 0.09, 0.635, 0.39]);
    grid(axPh, 'on'); set(axPh, 'XScale', 'log', 'XMinorGrid', 'on', 'YMinorGrid', 'on', 'Box', 'on');
    xlabel(axPh, 'Frequency (Hz)', 'FontWeight', 'bold');
    ylabel(axPh, 'Phase (deg)', 'FontWeight', 'bold');
    linkaxes([axMag, axPh], 'x');

    % 初始化串口下拉框、自定义预设列表与默认起步参数
    on_refresh_ports();
    refresh_saved_dropdown('');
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

    function refresh_saved_dropdown(selectName)
        names = sfra_presets('list');
        items = [{'(Custom / Unsaved)'}; names(:)];
        val = 1;
        if ~isempty(selectName)
            idx = find(strcmp(names, selectName), 1);
            if ~isempty(idx)
                val = idx + 1;
            end
        end
        set(hSaved, 'String', items, 'Value', val);
        if val > 1
            set(hBtnDelPreset, 'Enable', 'on');
        else
            set(hBtnDelPreset, 'Enable', 'off');
        end
    end

    function on_saved_selected(~, ~)
        val = get(hSaved, 'Value');
        if val <= 1
            set(hBtnDelPreset, 'Enable', 'off');
            return;
        end
        items = get(hSaved, 'String');
        name = items{val};
        set(hBtnDelPreset, 'Enable', 'on');
        try
            app.cfg = sfra_presets(name);
            apply_cfg_to_ui(app.cfg);
            set_status({sprintf('Loaded custom preset: "%s" (%s)', app.cfg.presetName, app.cfg.measureType), ...
                        sprintf('fs = %.0f Hz, Range = [%.1f, %.1f] Hz, Amp = %.4g', ...
                        app.cfg.fs, app.cfg.fStart, app.cfg.fStop, app.cfg.amp)});
        catch ME
            set_status({['Load preset failed: ' ME.message]});
        end
    end

    function on_save_preset(~, ~)
        if app.running
            return;
        end
        [okCfg, cfg, errMsg] = read_cfg_from_ui();
        if ~okCfg
            set_status({['Cannot save invalid preset: ' errMsg]});
            return;
        end
        try
            sfra_plan_freqs(cfg);
            existed = sfra_presets('save', cfg.presetName, cfg);
            refresh_saved_dropdown(cfg.presetName);
            if existed
                set_status({sprintf('Updated custom preset "%s" in user_presets.json.', cfg.presetName)});
            else
                set_status({sprintf('Saved custom preset "%s" to user_presets.json.', cfg.presetName)});
            end
        catch ME
            set_status({['Save preset error: ' ME.message]});
        end
    end

    function on_delete_preset(~, ~)
        if app.running
            return;
        end
        val = get(hSaved, 'Value');
        if val <= 1
            return;
        end
        items = get(hSaved, 'String');
        name = items{val};
        sfra_presets('delete', name);
        refresh_saved_dropdown('');
        set_status({sprintf('Deleted custom preset "%s".', name)});
    end

    function on_test_connect(~, ~)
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

        set(hConnLabel, 'String', ['Link: Testing ' portName '...'], 'ForegroundColor', [0.2, 0.2, 0.7]);
        drawnow;
        spTmp = [];
        try
            spTmp = sfra_comm('open', portName, baud);
            ok = sfra_comm('ping', spTmp);
            sfra_comm('close', spTmp);
            if ok
                set(hConnLabel, 'String', ['Link: Connection OK (' portName ')'], ...
                    'ForegroundColor', [0.1, 0.55, 0.2]);
                set_status({['Test Connect OK on ' portName ' -> DSP replied OK,SFRA.']});
            else
                set(hConnLabel, 'String', ['Link: No reply on ' portName], ...
                    'ForegroundColor', [0.8, 0.1, 0.1]);
                set_status({['Test Connect failed on ' portName '. Check GPIO35/36 & POWER_CFG_SFRA_ENABLE.']});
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
            set_status({sprintf('Opening %s @ %d bps & testing connection...', portName, cfg.baudRate)});
            drawnow;
            app.sp = sfra_comm('open', portName, cfg.baudRate);
            cleanupSp = onCleanup(@() close_active_serial()); %#ok<NASGU>

            if ~sfra_comm('ping', app.sp)
                error('sfra_gui:ConnectFailed', 'No "OK,SFRA" response from DSP.');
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
        % 无需硬件，按当前参数用单精度 F28335 旋转内核实时演示（open_loop 演示 RHPZ，其余演示 LPF）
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

        isOl = strcmpi(cfg.measureType, 'open_loop');
        if isOl
            wi = 2 * pi * (0.024 * cfg.fs);
            wp = 2 * pi * (0.090 * cfg.fs);
            wz = 2 * pi * (0.180 * cfg.fs);
            [bT, aT] = build_tustin_rhpz_demo(wi, wp, wz, 1 / cfg.fs);
            stepFn = @(x, st) step_iir2_demo(x, st, bT, aT);
            initSt = zeros(4, 1);
            demoTitle = sprintf('%s [Offline Demo RHPZ, fs = %.0f Hz]', cfg.presetName, cfg.fs);
        else
            aLpf = 1 - exp(-2 * pi * 0.01);
            stepFn = @(x, st) step_lpf_demo(x, st, aLpf);
            initSt = 0.0;
            demoTitle = sprintf('%s [Offline Demo LPF fc = %.1f Hz, fs = %.0f Hz]', ...
                cfg.presetName, 0.01 * cfg.fs, cfg.fs);
        end

        tStart = tic;
        nDone = 0;
        for k = 1:nPts
            if app.stopRequested || ~isvalid(fig)
                break;
            end
            [xi, xq, yi, yq] = sim_single_point( ...
                plan.k1(k), plan.k2(k), plan.amp(k), plan.settleN(k), plan.measN(k), stepFn, initSt);
            raw.XI(k) = xi; raw.XQ(k) = xq; raw.YI(k) = yi; raw.YQ(k) = yq;
            nDone = k;

            update_live_plot_and_status(hLiveMag, hLivePh, plan, raw, cfg, k, nPts);
            drawnow;
        end

        if nDone >= 2 && isvalid(fig)
            [subPlan, subRaw] = slice_completed(plan, raw, nDone);
            demoCfg = cfg;
            demoCfg.titleEn = demoTitle;
            res = sfra_postprocess(subPlan, subRaw, demoCfg);

            zInv = exp(-1i * 2 * pi * subPlan.freq_Hz / cfg.fs);
            if isOl
                Htrue = (bT(1) + bT(2)*zInv + bT(3)*(zInv.^2)) ./ (1 + aT(2)*zInv + aT(3)*(zInv.^2));
                phRef = unwrap(angle(Htrue)) * (180 / pi);
                while phRef(1) > 0, phRef = phRef - 360; end
                refLbl = 'Analytical RHPZ Model';
            else
                Htrue = aLpf ./ (1 - (1 - aLpf) * zInv);
                phRef = unwrap(angle(Htrue)) * (180 / pi);
                refLbl = 'Analytical LPF';
            end
            refModel = struct('freq_Hz', subPlan.freq_Hz, ...
                'mag_dB', 20 * log10(abs(Htrue)), ...
                'phase_deg', phRef, 'label', refLbl);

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
        tag = sfra_presets('sanitize_tag', app.lastCfg.presetName);
        defaultName = fullfile(resultsDir, sprintf('sfra_%s_%s.mat', tag, stamp));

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
        tag = sfra_presets('sanitize_tag', app.lastCfg.presetName);
        defaultName = fullfile(resultsDir, sprintf('sfra_%s_%s.png', tag, stamp));

        [fileName, pathName] = uiputfile({'*.png', 'PNG Image (*.png)'}, 'Save Clean Bode Figure', defaultName);
        if isequal(fileName, 0)
            return;
        end

        pngPath = fullfile(pathName, fileName);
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

        hw = 740; hh = 640;
        hx = max(60, round((scr(3) - hw) / 2));
        hy = max(60, round((scr(4) - hh) / 2));

        app.helpFig = figure('Name', 'SFRA 上位机参数与界面说明', ...
            'NumberTitle', 'off', 'Color', [0.97, 0.97, 0.98], ...
            'MenuBar', 'none', 'ToolBar', 'none', ...
            'Position', [hx, hy, hw, hh]);

        helpLines = { ...
            '================ 1. Serial (SCI-A) 串口连接区 ================'; ...
            '• Port         : 选择连接 F28335 SCI-A（GPIO35 TX / GPIO36 RX）的 COM 口。'; ...
            '                 高压实测务必使用电气隔离 USB-TTL 模块，插拔后点 Refresh 刷新。'; ...
            '• Baud         : 串口波特率（bps），默认 115200，须与 power_config.h 中配置一致。'; ...
            '• Refresh      : 重新扫描电脑当前可用的串口列表。'; ...
            '• Test Connect : 发送握手指令 "P" 检测连接，收到 "OK,SFRA" 说明串口与 DSP 后台正常。'; ...
            ''; ...
            '================ 2. Sweep Parameters 扫频参数与自定义预设区 ================'; ...
            '• Saved / Del  : 加载或删除已保存在 sfra/matlab/user_presets.json 中的自定义预设。'; ...
            '                 默认停在 (Custom / Unsaved)，不保存预设也可直接改名开扫！'; ...
            '• Name / Save  : 自由输入本次测量名称（如 boost_gid_24V、inv_tv_50Hz），自动用于'; ...
            '                 图表标题与手动保存文件名；需要复用时点 Save 保存（同名覆盖、新名新增）。'; ...
            '• Mode         : 测量类型：'; ...
            '                 - plant       : 被控对象（如 G_id / G_vi），不标裕度虚线、启用削波自检'; ...
            '                 - open_loop   : 开环环路增益 T(s)，自动计算并标注 fc / PM / GM'; ...
            '                 - closed_loop : 闭环响应 T_cl(s)'; ...
            '• Line Sync    : 工频干扰抑制策略：'; ...
            '                 - None         : 常规整周期对数扫频'; ...
            '                 - Avoid 100 Hz : Boost 带载时避开 100/200/300 Hz 纹波频点'; ...
            '                 - Align 50 Hz  : 逆变带 50 Hz 基波时强制 20 ms 整周期对齐并避开奇次谐波'; ...
            '• fs (Hz)      : 【关键】SFRA 探针实际执行频率（控制频率，不是 PWM 开关频率！）。'; ...
            '                 本工程 Boost 电流环/逆变环填 50000；Boost V_75 中环(10分频)填 5000。'; ...
            '• fStart/fStop : 扫频起止频率（Hz），受奈奎斯特限制必须满足 0 < fStart < fStop < 0.49*fs。'; ...
            '• Pts / Dec    : 每十倍频扫频点数，推荐 15 ~ 25。'; ...
            '• Amp          : 注入正弦峰值幅值（占空比 0.005~0.02、电流 0.05~0.3 A、V_75 0.5~2 V、'; ...
            '                 逆变电压 3~8 V），DSP 端 POWER_CFG_SFRA_MAX_AMP 做最终安全硬限幅。'; ...
            ''; ...
            '================ 3. Run Control 启停控制区 ================'; ...
            '• Start Sweep  : 自动先做 Test Connect 握手，再逐频点测量并实时绘制右侧 Bode 图。'; ...
            '• Stop (S)     : 急停按钮，立即向 DSP 发送 "S" 撤销扰动；已测频点仍保留可保存。'; ...
            '• Offline Demo : 无硬件演示，按当前 Mode/fs 在本地模拟 F28335 单精度内核扫频。'; ...
            '• Help (?)     : 打开本中文说明窗口。'; ...
            ''; ...
            '================ 4. Manual Save 手动保存区（绝不自动保存） ================'; ...
            '• Save Data    : 弹窗手动导出 .mat（附带同名 .csv）或仅 .csv，文件名自动带 Name。'; ...
            '• Save PNG     : 导出 200 DPI 纯净双子图 Bode 图片（不含左侧控制面板）。'; ...
            ''; ...
            '================ 5. Status & Margins 状态与裕度区 ================'; ...
            '• fc / PM / f180 / GM：0 dB 穿越频率、相位裕度（建议 >=45~60 deg）、-180 deg 频率、'; ...
            '  增益裕度（建议 >=6~10 dB）；WARN: clipped 表示激励可能触及限幅削波，请调小 Amp。' ...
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
        set(hName,   'String', char(cfg.presetName));
        mIdx = find(strcmpi(modeKeys, cfg.measureType), 1);
        if isempty(mIdx), mIdx = 1; end
        set(hMode, 'Value', mIdx);

        lsIdx = 1;
        if isfield(cfg, 'lineSyncMode')
            found = find(strcmpi(lineSyncKeys, cfg.lineSyncMode), 1);
            if ~isempty(found), lsIdx = found; end
        end
        set(hLineSync, 'Value', lsIdx);

        set(hBaud,   'String', num2str(cfg.baudRate));
        set(hFs,     'String', num2str(cfg.fs));
        set(hFStart, 'String', num2str(cfg.fStart));
        set(hFStop,  'String', num2str(cfg.fStop));
        set(hPts,    'String', num2str(cfg.ptsPerDec));
        set(hAmp,    'String', num2str(cfg.amp));
    end

    function [ok, cfg, errMsg] = read_cfg_from_ui()
        ok = false; errMsg = '';
        cfg = sfra_presets('default');
        nameRaw = strtrim(get(hName, 'String'));
        if isempty(nameRaw)
            nameRaw = 'custom_sweep';
        end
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

        mKey  = modeKeys{get(hMode, 'Value')};
        lsKey = lineSyncKeys{get(hLineSync, 'Value')};

        cfg.presetName  = nameRaw;
        cfg.measureType = mKey;
        if strcmp(mKey, 'open_loop')
            cfg.phaseWrapMode = 'neg360';
        else
            cfg.phaseWrapMode = 'pm180';
        end
        cfg.baudRate  = baud;
        cfg.fs        = fs;
        cfg.fStart    = fStart;
        cfg.fStop     = fStop;
        cfg.ptsPerDec = round(pts);
        cfg.amp       = amp;
        cfg = sfra_presets('apply_line_sync', cfg, lsKey);
        cfg.titleEn   = sprintf('%s (%s, fs = %.0f Hz)', nameRaw, mKey, fs);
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
        set([hPort, hBtnRefresh, hBaud, hBtnTestConn, hSaved, hName, hBtnSavePreset, ...
             hMode, hLineSync, hFs, hFStart, hFStop, hPts, hAmp, hBtnStart, hBtnDemo], 'Enable', state);
        if isRun
            set([hBtnDelPreset, hBtnSaveData, hBtnSavePng], 'Enable', 'off');
        else
            if get(hSaved, 'Value') > 1
                set(hBtnDelPreset, 'Enable', 'on');
            end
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
                    sprintf('Name: %s (click Stop to abort)', cfg.presetName)});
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

function [xi, xq, yi, yq] = sim_single_point(k1, k2, amp, settleN, measN, stepFn, initSt)
% 按 APP/sfra.c 单精度增量旋转内核模拟单个频点响应。
    k1f = single(k1); k2f = single(k2); ampf = single(amp);
    s = single(0.0); c = single(1.0);
    sumXI = single(0.0); sumXQ = single(0.0);
    sumYI = single(0.0); sumYQ = single(0.0);
    st = initSt;

    for n = 1:(settleN + measN)
        xInj = double(ampf * s);
        [yOut, st] = stepFn(xInj, st);
        if n > settleN
            xf = single(xInj); yf = single(yOut);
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

function [y, st] = step_lpf_demo(x, st, a)
    y = st + a * (x - st);
    st = y;
end

function [b, a] = build_tustin_rhpz_demo(wi, wp, wz, Ts)
    K = 2 / Ts;
    den0 = K * (1 + K / wp);
    b = [wi * (1 - K / wz), wi * 2, wi * (1 + K / wz)] / den0;
    a = [1.0, (-2 * K * K / wp) / den0, (-K * (1 - K / wp)) / den0];
end

function [y, st] = step_iir2_demo(x, st, b, a)
    y = b(1)*x + b(2)*st(1) + b(3)*st(2) - a(2)*st(3) - a(3)*st(4);
    st = [x; st(1); y; st(3)];
end

function resultsDir = ensure_results_dir()
% 返回并按需创建默认结果目录 sfra/matlab/results/。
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
