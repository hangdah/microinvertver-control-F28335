function plan = sfra_plan_freqs(cfg)
% SFRA_PLAN_FREQS 根据扫频配置生成整周期对齐的扫频计划与 DSP 增量旋转参数。
%
% 输入:
%   cfg  - 由 sfra_presets() 返回并可按需微调的配置结构体
%
% 输出:
%   plan - 扫频计划结构体，包含:
%          .id         (1..N 频点序号)
%          .freq_Hz    (实际整周期对齐后的扫频频率, Hz)
%          .dTheta     (每拍数字角步进 2*pi*f/fs, rad)
%          .k1         (双精度 2*sin(dTheta/2)^2，下发给 DSP)
%          .k2         (双精度 sin(dTheta)，下发给 DSP)
%          .amp        (各频点注入幅值)
%          .settleN    (稳定等待拍数)
%          .measN      (积分测量拍数)
%          .timeoutSec (建议单频点读取超时, s)
%          .totalEstSec (整轮扫频预计耗时, s)

    fs = cfg.fs;
    if fs <= 0
        error('sfra_plan_freqs:InvalidFs', 'Sampling frequency fs must be positive.');
    end
    if cfg.fStart <= 0 || cfg.fStop <= cfg.fStart || cfg.fStop >= 0.49 * fs
        error('sfra_plan_freqs:InvalidFreqRange', ...
            'Frequency range [%.3g, %.3g] Hz must satisfy 0 < fStart < fStop < 0.49*fs.', ...
            cfg.fStart, cfg.fStop);
    end

    % 1. 按每十倍频点数生成初始对数目标频点
    decades = log10(cfg.fStop / cfg.fStart);
    nTarget = max(2, round(decades * cfg.ptsPerDec) + 1);
    fTargetList = logspace(log10(cfg.fStart), log10(cfg.fStop), nTarget);

    % 2. 逐点执行谐波避让与整周期对齐（必要时兼顾 50 Hz 20 ms 整周期对齐）
    fActualArr = zeros(nTarget, 1);
    settleNArr = zeros(nTarget, 1);
    measNArr   = zeros(nTarget, 1);

    useLineAlign = isfield(cfg, 'alignLineFreqHz') && cfg.alignLineFreqHz > 0;
    if useLineAlign
        lineSamples = round(fs / cfg.alignLineFreqHz);
        if abs(fs / cfg.alignLineFreqHz - lineSamples) > 1e-6
            warning('sfra_plan_freqs:NonIntegerLinePeriod', ...
                'fs / alignLineFreqHz is not an exact integer; rounded to %d samples.', lineSamples);
        end
    end

    for k = 1:nTarget
        fReq = shift_away_from_harmonics(fTargetList(k), cfg);
        fReq = min(max(fReq, cfg.fStart * 0.8), 0.48 * fs);

        if useLineAlign
            % 工频正交对齐模式：measN 为工频周期（如 20 ms = 1000 拍）的整数倍 nLine >= 2
            minDur = max(cfg.minMeasSec, cfg.measCycles / fReq);
            nLine  = max(2, ceil(minDur * cfg.alignLineFreqHz));
            maxLine = max(2, floor(cfg.maxMeasSec * cfg.alignLineFreqHz));
            nLine  = min(nLine, maxLine);

            measN = nLine * lineSamples;
            % 在 DFT 频点栅格 f = m * fs / measN 上取最接近且避开工频谐波的整数 bin m
            m = max(1, round(fReq * measN / fs));
            m = adjust_bin_avoid_line(m, nLine, measN, fs, cfg);
            fActual = m * fs / measN;
        else
            % 常规模式：凑整周期并反算精确 fActual，消除频谱泄漏
            measCycles = max(cfg.measCycles, ceil(cfg.minMeasSec * fReq));
            if (measCycles / fReq) > cfg.maxMeasSec
                measCycles = max(2, floor(cfg.maxMeasSec * fReq));
            end
            measN   = max(4, round(measCycles * fs / fReq));
            fActual = measCycles * fs / measN;
        end

        % 稳定等待拍数：满足最少周期数与最小时长，并受最大等待时间限制
        settleDur = max(cfg.settleCycles / fActual, cfg.minSettleSec);
        settleDur = min(settleDur, cfg.maxSettleSec);
        settleN   = max(0, round(settleDur * fs));

        fActualArr(k) = fActual;
        settleNArr(k) = settleN;
        measNArr(k)   = measN;
    end

    % 3. 排序并去除因栅格对齐产生的重复频点
    [fActualArr, sortIdx] = sort(fActualArr);
    settleNArr = settleNArr(sortIdx);
    measNArr   = measNArr(sortIdx);

    keepMask = [true; diff(fActualArr) > 1e-6];
    fActualArr = fActualArr(keepMask);
    settleNArr = settleNArr(keepMask);
    measNArr   = measNArr(keepMask);

    % 4. 计算双精度增量旋转步进系数 k1, k2 与分段注入幅值
    nPts   = numel(fActualArr);
    dTheta = 2 * pi * fActualArr / fs;
    k1     = 2 * (sin(0.5 * dTheta) .^ 2);
    k2     = sin(dTheta);

    if any(k1 <= 0) || any(k1 >= 2) || any(k2 <= 0) || any(k2 > 1)
        error('sfra_plan_freqs:InvalidStep', ...
            'Computed k1/k2 out of DSP valid range (0 < dTheta < pi).');
    end

    ampArr = evaluate_amp_schedule(fActualArr, cfg);
    measSec = (settleNArr + measNArr) / fs;
    timeoutSec = 2.0 * measSec + 1.5;

    plan = struct();
    plan.id          = (1:nPts).';
    plan.freq_Hz     = fActualArr;
    plan.dTheta      = dTheta;
    plan.k1          = k1;
    plan.k2          = k2;
    plan.amp         = ampArr;
    plan.settleN     = settleNArr;
    plan.measN       = measNArr;
    plan.timeoutSec  = timeoutSec;
    plan.totalEstSec = sum(measSec) + 0.05 * nPts;
end

function fOut = shift_away_from_harmonics(fIn, cfg)
% 将落入工频谐波禁区的目标频率微移至禁区外缘。
    fOut = fIn;
    if ~isfield(cfg, 'avoidLineFreqHz') || cfg.avoidLineFreqHz <= 0 || isempty(cfg.avoidHarmonics)
        return;
    end
    harmFreqs = cfg.avoidLineFreqHz * cfg.avoidHarmonics;
    band = cfg.avoidBandHz;

    for idx = 1:numel(harmFreqs)
        fh = harmFreqs(idx);
        if abs(fOut - fh) < band
            if fOut >= fh
                fOut = fh + band;
            else
                fOut = max(cfg.fStart * 0.8, fh - band);
            end
        end
    end
end

function mOut = adjust_bin_avoid_line(mIn, nLine, measN, fs, cfg)
% 确保工频对齐栅格下的整数 bin 不落在工频整数倍谐波或避让禁区内。
    maxBin = floor(0.48 * measN);
    mOut = min(max(1, mIn), maxBin);

    isForbidden = @(m) (mod(m, nLine) == 0) || ...
        (~isempty(cfg.avoidHarmonics) && cfg.avoidLineFreqHz > 0 && ...
         any(abs((m * fs / measN) - cfg.avoidLineFreqHz * cfg.avoidHarmonics) < cfg.avoidBandHz));

    if ~isForbidden(mOut)
        return;
    end

    % 优先向两侧搜索最近的合法 bin
    for delta = 1:max(nLine, 10)
        candUp = mOut + delta;
        if candUp <= maxBin && ~isForbidden(candUp)
            mOut = candUp;
            return;
        end
        candDn = mOut - delta;
        if candDn >= 1 && ~isForbidden(candDn)
            mOut = candDn;
            return;
        end
    end
end

function ampArr = evaluate_amp_schedule(freqArr, cfg)
% 根据恒定幅值或分段幅值表 [freq_Hz, amp] 计算每个频点的注入幅值。
    if ~isfield(cfg, 'ampSchedule') || isempty(cfg.ampSchedule)
        ampArr = repmat(cfg.amp, size(freqArr));
        return;
    end
    tbl = sortrows(cfg.ampSchedule, 1);
    fClamped = min(max(freqArr, tbl(1, 1)), tbl(end, 1));
    ampArr = interp1(log10(tbl(:, 1)), tbl(:, 2), log10(fClamped), 'linear');
end
