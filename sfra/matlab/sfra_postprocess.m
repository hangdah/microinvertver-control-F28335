function res = sfra_postprocess(plan, raw, cfg)
% SFRA_POSTPROCESS 根据单频正交解调结果计算复数频率响应 H(jw)、稳定裕度及数据自检。
%
% 输入:
%   plan - sfra_plan_freqs() 生成的扫频计划
%   raw  - 结构体，含列向量 .XI, .XQ, .YI, .YQ（长度与 plan.freq_Hz 一致）
%   cfg  - 配置结构体（读取 measureType 与 phaseWrapMode）
%
% 输出:
%   res  - 完整后处理结果结构体，包含 freq_Hz, H, mag_dB, phase_deg,
%          fc_Hz, PM_deg, f180_Hz, GM_dB, X_amp, Y_amp, X_ratio, clipMask, lowSnrMask 等

    f  = plan.freq_Hz(:);
    XI = raw.XI(:);
    XQ = raw.XQ(:);
    YI = raw.YI(:);
    YQ = raw.YQ(:);
    amp = plan.amp(:);

    % 1. 复相量与频率响应 H(jw) = (YI - j*YQ) / (XI - j*XQ)
    X = XI - 1i * XQ;
    Y = YI - 1i * YQ;

    X_amp = 2 * abs(X);
    Y_amp = 2 * abs(Y);

    validDen = abs(X) > 1e-12;
    H = nan(size(f));
    H(validDen) = Y(validDen) ./ X(validDen);

    mag_dB = 20 * log10(abs(H));
    phase_deg = nan(size(f));
    if any(validDen)
        ph = unwrap(angle(H(validDen))) * (180 / pi);
        ph = align_initial_phase(ph, cfg.phaseWrapMode);
        phase_deg(validDen) = ph;
    end

    % 2. 激励幅值削波与底噪自检（按测量类型区分，避免开环低频误差小引起误报）
    X_ratio = X_amp ./ max(amp, 1e-12);
    clipMask   = false(size(f));
    lowSnrMask = ~validDen;

    mType = lower(char(cfg.measureType));
    if strcmp(mType, 'plant') || strcmp(mType, 'closed_loop')
        % 直接观测激励端时，实际基波幅值明显低于给定 amp 说明可能发生限幅削波
        clipMask = validDen & (X_ratio < 0.80);
    end

    % 3. 纯基础 MATLAB 对数频率插值提取穿越频率 fc、相位裕度 PM 与增益裕度 GM
    [fc_Hz, PM_deg, allFc, allPM]       = find_gain_crossover(f, mag_dB, phase_deg);
    [f180_Hz, GM_dB, allF180, allGM]    = find_phase_crossover(f, mag_dB, phase_deg);

    res = struct();
    res.freq_Hz    = f;
    res.amp        = amp;
    res.XI         = XI;
    res.XQ         = XQ;
    res.YI         = YI;
    res.YQ         = YQ;
    res.H          = H;
    res.mag_dB     = mag_dB;
    res.phase_deg  = phase_deg;
    res.X_amp      = X_amp;
    res.Y_amp      = Y_amp;
    res.X_ratio    = X_ratio;
    res.clipMask   = clipMask;
    res.lowSnrMask = lowSnrMask;
    res.fc_Hz      = fc_Hz;
    res.PM_deg     = PM_deg;
    res.f180_Hz    = f180_Hz;
    res.GM_dB      = GM_dB;
    res.allFc_Hz   = allFc;
    res.allPM_deg  = allPM;
    res.allF180_Hz = allF180;
    res.allGM_dB   = allGM;
end

function phOut = align_initial_phase(phIn, mode)
% 按指定约定平移首点相位（整体加减 360 度的整数倍，保持连续性）。
    phOut = phIn;
    if isempty(phOut)
        return;
    end
    switch lower(char(mode))
        case 'neg360'
            % 对齐到 (-360, 0]，适合直接读取相对于 -180 deg 的相位裕度
            while phOut(1) > 0
                phOut = phOut - 360;
            end
            while phOut(1) <= -360
                phOut = phOut + 360;
            end
        otherwise
            % 对齐到 (-180, 180]
            while phOut(1) > 180
                phOut = phOut - 360;
            end
            while phOut(1) <= -180
                phOut = phOut + 360;
            end
    end
end

function [fc, pm, allFc, allPM] = find_gain_crossover(f, mag_dB, phase_deg)
% 查找 mag_dB = 0 dB 穿越点并插值相位裕度 PM = 180 + phase(fc)。
    fc = NaN; pm = NaN;
    allFc = []; allPM = [];
    downFc = []; downPM = [];

    logf = log10(f);
    for k = 1:(numel(f) - 1)
        m1 = mag_dB(k); m2 = mag_dB(k + 1);
        p1 = phase_deg(k); p2 = phase_deg(k + 1);
        if any(isnan([m1 m2 p1 p2]))
            continue;
        end
        if (m1 == 0) || (m1 * m2 < 0)
            if m1 == m2
                alpha = 0;
            else
                alpha = (0 - m1) / (m2 - m1);
            end
            fCross = 10 ^ (logf(k) + alpha * (logf(k + 1) - logf(k)));
            pCross = p1 + alpha * (p2 - p1);
            pmVal  = 180 + pCross;

            allFc(end + 1) = fCross; %#ok<AGROW>
            allPM(end + 1) = pmVal;  %#ok<AGROW>
            if m1 > 0 && m2 <= 0
                downFc(end + 1) = fCross; %#ok<AGROW>
                downPM(end + 1) = pmVal;  %#ok<AGROW>
            end
        end
    end

    % 优先取最高频的下穿 0 dB 点作为主穿越频率
    if ~isempty(downFc)
        fc = downFc(end);
        pm = downPM(end);
    elseif ~isempty(allFc)
        fc = allFc(end);
        pm = allPM(end);
    end
end

function [f180, gm, allF180, allGM] = find_phase_crossover(f, mag_dB, phase_deg)
% 查找 phase_deg = -180 deg（及 -180 - 360*n）穿越点并插值增益裕度 GM = -mag(f180)。
    f180 = NaN; gm = NaN;
    allF180 = []; allGM = [];

    logf = log10(f);
    targetPhase = -180;
    for k = 1:(numel(f) - 1)
        m1 = mag_dB(k); m2 = mag_dB(k + 1);
        p1 = phase_deg(k); p2 = phase_deg(k + 1);
        if any(isnan([m1 m2 p1 p2]))
            continue;
        end
        d1 = p1 - targetPhase;
        d2 = p2 - targetPhase;
        if (d1 == 0) || (d1 * d2 < 0)
            if d1 == d2
                alpha = 0;
            else
                alpha = (0 - d1) / (d2 - d1);
            end
            fCross = 10 ^ (logf(k) + alpha * (logf(k + 1) - logf(k)));
            mCross = m1 + alpha * (m2 - m1);
            gmVal  = -mCross;

            allF180(end + 1) = fCross; %#ok<AGROW>
            allGM(end + 1)   = gmVal;  %#ok<AGROW>
        end
    end

    % 取最保守（最小增益裕度）的 -180 deg 穿越点作为主 GM
    if ~isempty(allGM)
        [~, idxMin] = min(allGM);
        f180 = allF180(idxMin);
        gm   = allGM(idxMin);
    end
end
