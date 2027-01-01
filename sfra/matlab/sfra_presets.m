function out = sfra_presets(actionOrName, varargin)
% SFRA_PRESETS 提供 SFRA 默认配置构造及用户自定义预设（user_presets.json）的读写管理。
%
% 用法:
%   cfg   = sfra_presets()                            % 返回通用默认起步配置（不强制保存）
%   cfg   = sfra_presets('default')                   % 同上
%   cfg   = sfra_presets('my_boost_gid')              % 从 user_presets.json 加载指定自定义预设
%   names = sfra_presets('list')                      % 返回所有已保存自定义预设名称 (cellstr)
%   sfra_presets('save', name, cfg)                   % 保存或覆盖指定名称的自定义预设
%   sfra_presets('delete', name)                      % 删除指定名称的自定义预设
%   cfg   = sfra_presets('apply_line_sync', cfg, mode)% 将 'none'/'avoid100'/'align50' 写入谐波/对齐字段
%   tag   = sfra_presets('sanitize_tag', name)        % 将自由名称清洗为安全文件名片段

    if nargin < 1 || isempty(actionOrName)
        out = make_default_cfg();
        return;
    end

    key = strtrim(char(actionOrName));
    switch lower(key)
        case 'default'
            out = make_default_cfg();
        case 'list'
            items = load_all_items();
            names = cell(numel(items), 1);
            for i = 1:numel(items)
                names{i} = char(items{i}.presetName);
            end
            out = sort(names);
        case 'save'
            if numel(varargin) < 2
                error('sfra_presets:MissingArgs', 'Usage: sfra_presets(''save'', name, cfg)');
            end
            out = save_preset_item(strtrim(char(varargin{1})), varargin{2});
        case 'delete'
            if numel(varargin) < 1
                error('sfra_presets:MissingArgs', 'Usage: sfra_presets(''delete'', name)');
            end
            out = delete_preset_item(strtrim(char(varargin{1})));
        case 'apply_line_sync'
            if numel(varargin) < 2
                error('sfra_presets:MissingArgs', 'Usage: sfra_presets(''apply_line_sync'', cfg, mode)');
            end
            out = apply_line_sync(varargin{1}, varargin{2});
        case 'sanitize_tag'
            if numel(varargin) < 1
                out = 'custom_sweep';
            else
                out = sanitize_file_tag(varargin{1});
            end
        otherwise
            % 按自定义预设名称查找加载
            items = load_all_items();
            for i = 1:numel(items)
                if strcmp(char(items{i}.presetName), key)
                    out = hydrate_cfg(items{i});
                    return;
                end
            end
            error('sfra_presets:NotFound', ...
                'Custom preset "%s" not found in user_presets.json. Use ''default'' or save it in sfra_gui first.', key);
    end
end

function cfg = make_default_cfg()
% 返回单一简洁的默认起步配置结构体。
    cfg = struct();
    cfg.presetName       = 'custom_sweep';
    cfg.titleEn          = 'custom_sweep (plant, fs = 50000 Hz)';
    cfg.measureType      = 'plant';         % 'plant' | 'open_loop' | 'closed_loop'
    cfg.lineSyncMode     = 'none';          % 'none' | 'avoid100' | 'align50'
    cfg.fs               = 50000;           % 探针实际执行频率（控制频率）, Hz
    cfg.baudRate         = 115200;          % SCI-A 波特率, bps
    cfg.fStart           = 50;              % 起始频率, Hz
    cfg.fStop            = 10000;           % 截止频率, Hz
    cfg.ptsPerDec        = 20;              % 每十倍频点数
    cfg.amp              = 0.01;            % 默认注入幅值
    cfg.ampSchedule      = [];              % 可选分段幅值表 [freq_Hz, amp]
    cfg.settleCycles     = 8;               % 单频点最少稳定等待周期数
    cfg.minSettleSec     = 0.02;            % 单频点最少稳定时间, s
    cfg.maxSettleSec     = 0.50;            % 单频点最大稳定时间, s
    cfg.measCycles       = 15;              % 单频点最少积分周期数
    cfg.minMeasSec       = 0.08;            % 单频点最少积分时间, s
    cfg.maxMeasSec       = 1.50;            % 单频点最大积分时间, s
    cfg.alignLineFreqHz  = 0;               % >0 时强制 measN 为工频整周期倍数
    cfg.avoidLineFreqHz  = 0;               % >0 时避开该工频及其指定次谐波
    cfg.avoidHarmonics   = [];              % 避让谐波次数向量
    cfg.avoidBandHz      = 2.0;             % 谐波禁区半宽, Hz
    cfg.phaseWrapMode    = 'pm180';         % 'pm180' 或 'neg360'
    cfg.maxRetries       = 2;               % 串口超时/帧错最大重试次数
end

function cfg = apply_line_sync(cfg, mode)
% 将精简的 Line Sync 下拉模式映射到底层谐波避让与 20 ms 整周期对齐字段。
    m = lower(strtrim(char(mode)));
    switch m
        case 'avoid100'
            cfg.lineSyncMode    = 'avoid100';
            cfg.alignLineFreqHz = 0;
            cfg.avoidLineFreqHz = 100;
            cfg.avoidHarmonics  = 1:3;
            cfg.avoidBandHz     = 3.0;
        case 'align50'
            cfg.lineSyncMode    = 'align50';
            cfg.alignLineFreqHz = 50;
            cfg.avoidLineFreqHz = 50;
            cfg.avoidHarmonics  = 1:2:15;
            cfg.avoidBandHz     = 2.0;
        otherwise
            cfg.lineSyncMode    = 'none';
            cfg.alignLineFreqHz = 0;
            cfg.avoidLineFreqHz = 0;
            cfg.avoidHarmonics  = [];
            cfg.avoidBandHz     = 2.0;
    end
end

function cfg = hydrate_cfg(item)
% 将 JSON 中读取的精简记录合并补全为完整 cfg 结构体。
    cfg = make_default_cfg();
    copyFields = {'presetName', 'measureType', 'lineSyncMode', 'baudRate', ...
                  'fs', 'fStart', 'fStop', 'ptsPerDec', 'amp'};
    for i = 1:numel(copyFields)
        fn = copyFields{i};
        if isfield(item, fn)
            cfg.(fn) = item.(fn);
        end
    end
    cfg.presetName = char(cfg.presetName);
    cfg.measureType = lower(char(cfg.measureType));
    if strcmp(cfg.measureType, 'open_loop')
        cfg.phaseWrapMode = 'neg360';
    else
        cfg.phaseWrapMode = 'pm180';
    end
    cfg = apply_line_sync(cfg, cfg.lineSyncMode);
    cfg.titleEn = sprintf('%s (%s, fs = %.0f Hz)', cfg.presetName, cfg.measureType, cfg.fs);
end

function pathStr = get_store_path()
% 返回自定义预设 JSON 存储路径 sfra/matlab/user_presets.json。
    pathStr = fullfile(fileparts(mfilename('fullpath')), 'user_presets.json');
end

function items = load_all_items()
% 读取全部自定义预设记录并统一返回为 cell 数组（兼容 0/1/N 条记录）。
    items = {};
    filePath = get_store_path();
    if ~exist(filePath, 'file')
        return;
    end
    try
        rawText = strtrim(fileread(filePath));
        if isempty(rawText)
            return;
        end
        decoded = jsondecode(rawText);
        if iscell(decoded)
            items = decoded(:);
        elseif isstruct(decoded)
            items = cell(numel(decoded), 1);
            for i = 1:numel(decoded)
                items{i} = decoded(i);
            end
        end
    catch
        items = {};
    end
end

function write_all_items(items)
% 将 cell 数组中所有预设记录序列化写入 user_presets.json（始终以 JSON 数组格式保存）。
    filePath = get_store_path();
    if isempty(items)
        jsonText = '[]';
    else
        arr = [items{:}];
        try
            jsonText = jsonencode(arr, 'PrettyPrint', true);
        catch
            jsonText = jsonencode(arr);
        end
        % 单元素结构体在 MATLAB 中 jsonencode 不会自动包方括号，显式包成数组以便统一读取
        if numel(arr) == 1 && ~startsWith(strtrim(jsonText), '[')
            jsonText = sprintf('[\n%s\n]', jsonText);
        end
    end
    fid = fopen(filePath, 'w', 'n', 'UTF-8');
    if fid < 0
        error('sfra_presets:WriteFailed', 'Cannot open %s for writing.', filePath);
    end
    cleanupFid = onCleanup(@() fclose(fid)); %#ok<NASGU>
    fwrite(fid, jsonText, 'char');
end

function existed = save_preset_item(name, cfg)
% 新增或覆盖指定名称的自定义预设。
    if isempty(name)
        error('sfra_presets:EmptyName', 'Preset name cannot be empty.');
    end
    rec = struct();
    rec.presetName   = name;
    rec.measureType  = lower(char(cfg.measureType));
    if isfield(cfg, 'lineSyncMode')
        rec.lineSyncMode = lower(char(cfg.lineSyncMode));
    else
        rec.lineSyncMode = 'none';
    end
    rec.baudRate  = cfg.baudRate;
    rec.fs        = cfg.fs;
    rec.fStart    = cfg.fStart;
    rec.fStop     = cfg.fStop;
    rec.ptsPerDec = cfg.ptsPerDec;
    rec.amp       = cfg.amp;

    items = load_all_items();
    existed = false;
    for i = 1:numel(items)
        if strcmp(char(items{i}.presetName), name)
            items{i} = rec;
            existed = true;
            break;
        end
    end
    if ~existed
        items{end + 1, 1} = rec;
    end
    write_all_items(items);
end

function removed = delete_preset_item(name)
% 删除指定名称的自定义预设。
    items = load_all_items();
    keep = {};
    removed = false;
    for i = 1:numel(items)
        if strcmp(char(items{i}.presetName), name)
            removed = true;
        else
            keep{end + 1, 1} = items{i}; %#ok<AGROW>
        end
    end
    if removed
        write_all_items(keep);
    end
end

function tag = sanitize_file_tag(name)
% 将任意自定义名称清洗为安全文件名片段。
    s = strtrim(char(name));
    s = regexprep(s, '[^A-Za-z0-9_-]+', '_');
    s = regexprep(s, '^_+|_+$', '');
    if isempty(s)
        tag = 'custom_sweep';
    else
        tag = s;
    end
end
