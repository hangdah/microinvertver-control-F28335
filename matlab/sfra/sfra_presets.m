function cfg = sfra_presets(presetName)
% SFRA_PRESETS 返回微型逆变器各环路的 SFRA 扫频预设配置结构体。
%
% 用法:
%   cfg = sfra_presets('self_lpf')     % 无功率一阶低通自环校验 (50 kHz)
%   cfg = sfra_presets('boost_gid')    % Boost 被控对象 G_id(s) = I_L / D (50 kHz)
%   cfg = sfra_presets('boost_ti')     % Boost 电流内环开环增益 T_i(s) (50 kHz)
%   cfg = sfra_presets('boost_tv75')   % Boost V_75 电压中环开环增益 T_v75(s) (5 kHz)
%   cfg = sfra_presets('inv_ti')       % 逆变电流内环开环增益 T_i_inv(s) (50 kHz)
%   cfg = sfra_presets('inv_tv')       % 逆变电压外环开环增益 T_v_inv(s) (50 kHz)
%
% 注意:
%   上板实测前请同步核对 APP/sfra.c 中的 sfra_controller.Config.MaxAmp 安全幅值上限。

    if nargin < 1 || isempty(presetName)
        presetName = 'self_lpf';
    end
    key = lower(strtrim(char(presetName)));

    % 通用默认字段
    cfg = struct();
    cfg.presetName       = key;
    cfg.titleEn          = 'SFRA Bode Plot';
    cfg.measureType      = 'open_loop';     % 'plant' | 'open_loop' | 'closed_loop'
    cfg.fs               = 50000;           % 探针所在中断采样率, Hz
    cfg.baudRate         = 115200;          % SCI-A 波特率, bps
    cfg.fStart           = 50;              % 起始频率, Hz
    cfg.fStop            = 10000;           % 截止频率, Hz
    cfg.ptsPerDec        = 20;              % 每十倍频点数
    cfg.amp              = 0.01;            % 默认注入幅值（被控点物理量纲）
    cfg.ampSchedule      = [];              % 可选分段幅值表 [freq_Hz, amp]，空表示恒定 cfg.amp
    cfg.settleCycles     = 8;               % 单频点最少稳定等待周期数
    cfg.minSettleSec     = 0.02;            % 单频点最少稳定时间, s
    cfg.maxSettleSec     = 0.50;            % 单频点最大稳定时间, s
    cfg.measCycles       = 15;              % 单频点最少积分周期数
    cfg.minMeasSec       = 0.08;            % 单频点最少积分时间, s（抑制开关噪声）
    cfg.maxMeasSec       = 1.50;            % 单频点最大积分时间, s（避免低频耗时过长）
    cfg.alignLineFreqHz  = 0;               % >0 时强制 measN 为工频整周期倍数（如逆变 50 Hz）
    cfg.avoidLineFreqHz  = 0;               % >0 时避开该工频及其指定次谐波
    cfg.avoidHarmonics   = [];              % 待避让谐波次数向量，如 [1 2 3] 或 [1 3 5 7]
    cfg.avoidBandHz      = 2.0;             % 谐波禁区半宽, Hz
    cfg.phaseWrapMode    = 'neg360';        % 'neg360': 首点对齐 (-360, 0]；'pm180': [-180, 180]
    cfg.maxRetries       = 2;               % 串口超时或帧错最大重试次数

    switch key
        case 'self_lpf'
            % 无功率软件一阶低通自环校验：建议 DSP MaxAmp >= 1.0f
            cfg.titleEn          = 'Self-Test First-Order LPF (fs = 50 kHz)';
            cfg.measureType      = 'plant';
            cfg.fs               = 50000;
            cfg.fStart           = 10;
            cfg.fStop            = 10000;
            cfg.ptsPerDec        = 20;
            cfg.amp              = 0.5;
            cfg.settleCycles     = 10;
            cfg.measCycles       = 20;
            cfg.minMeasSec       = 0.06;
            cfg.maxMeasSec       = 1.00;
            cfg.phaseWrapMode    = 'pm180';

        case 'boost_gid'
            % Boost 占空比 -> 电感电流对象 G_id(s)：建议 DSP MaxAmp = 0.03f
            cfg.titleEn          = 'Boost Plant G_id(s) = I_L / D (fs = 50 kHz)';
            cfg.measureType      = 'plant';
            cfg.fs               = 50000;
            cfg.fStart           = 50;
            cfg.fStop            = 10000;
            cfg.ptsPerDec        = 20;
            cfg.amp              = 0.01;
            cfg.avoidLineFreqHz  = 100;
            cfg.avoidHarmonics   = 1:3;
            cfg.avoidBandHz      = 3.0;
            cfg.phaseWrapMode    = 'pm180';

        case 'boost_ti'
            % Boost 电感电流内环开环增益 T_i(s)：建议 DSP MaxAmp = 0.30f (A)
            cfg.titleEn          = 'Boost Current Loop Gain T_i(s) (fs = 50 kHz)';
            cfg.measureType      = 'open_loop';
            cfg.fs               = 50000;
            cfg.fStart           = 50;
            cfg.fStop            = 10000;
            cfg.ptsPerDec        = 20;
            cfg.amp              = 0.10;
            cfg.avoidLineFreqHz  = 100;
            cfg.avoidHarmonics   = 1:3;
            cfg.avoidBandHz      = 3.0;
            cfg.phaseWrapMode    = 'neg360';

        case 'boost_tv75'
            % Boost V_75 电压中环开环增益 T_v75(s)：5 kHz 分频块内，建议 DSP MaxAmp = 2.0f (V)
            cfg.titleEn          = 'Boost V75 Voltage Loop Gain T_v75(s) (fs = 5 kHz)';
            cfg.measureType      = 'open_loop';
            cfg.fs               = 5000;
            cfg.fStart           = 5;
            cfg.fStop            = 1000;
            cfg.ptsPerDec        = 20;
            cfg.amp              = 1.0;
            cfg.settleCycles     = 5;
            cfg.minSettleSec     = 0.05;
            cfg.maxSettleSec     = 0.80;
            cfg.measCycles       = 10;
            cfg.minMeasSec       = 0.10;
            cfg.maxMeasSec       = 2.00;
            cfg.avoidLineFreqHz  = 100;
            cfg.avoidHarmonics   = 1:3;
            cfg.avoidBandHz      = 3.0;
            cfg.phaseWrapMode    = 'neg360';

        case 'inv_ti'
            % 逆变电流内环开环增益 T_i_inv(s)：50 Hz 20 ms 整周期对齐，建议 DSP MaxAmp = 0.50f (A)
            cfg.titleEn          = 'Inverter Current Loop Gain T_i_inv(s) (fs = 50 kHz)';
            cfg.measureType      = 'open_loop';
            cfg.fs               = 50000;
            cfg.fStart           = 100;
            cfg.fStop            = 8000;
            cfg.ptsPerDec        = 20;
            cfg.amp              = 0.20;
            cfg.minMeasSec       = 0.10;
            cfg.alignLineFreqHz  = 50;
            cfg.avoidLineFreqHz  = 50;
            cfg.avoidHarmonics   = 1:2:15;
            cfg.avoidBandHz      = 2.0;
            cfg.phaseWrapMode    = 'neg360';

        case 'inv_tv'
            % 逆变电压外环开环增益 T_v_inv(s)：50 Hz 20 ms 整周期对齐，建议 DSP MaxAmp = 10.0f (V)
            cfg.titleEn          = 'Inverter Voltage Loop Gain T_v_inv(s) (fs = 50 kHz)';
            cfg.measureType      = 'open_loop';
            cfg.fs               = 50000;
            cfg.fStart           = 20;
            cfg.fStop            = 3000;
            cfg.ptsPerDec        = 20;
            cfg.amp              = 5.0;
            cfg.minMeasSec       = 0.10;
            cfg.maxMeasSec       = 1.60;
            cfg.alignLineFreqHz  = 50;
            cfg.avoidLineFreqHz  = 50;
            cfg.avoidHarmonics   = 1:2:15;
            cfg.avoidBandHz      = 2.0;
            cfg.phaseWrapMode    = 'neg360';

        otherwise
            error('sfra_presets:UnknownPreset', ...
                'Unknown preset "%s". Valid presets: self_lpf, boost_gid, boost_ti, boost_tv75, inv_ti, inv_tv.', ...
                key);
    end
end
