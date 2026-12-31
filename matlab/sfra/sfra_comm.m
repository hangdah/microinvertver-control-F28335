function varargout = sfra_comm(action, varargin)
% SFRA_COMM F28335 SCI-A SFRA 极简 ASCII 串口通信封装（基于 MATLAB R2019b+ serialport）。
%
% 支持的调用方式:
%   sp = sfra_comm('open', portName, baudRate)
%   ok = sfra_comm('ping', sp)
%   sfra_comm('stop', sp)
%   pt = sfra_comm('measure', sp, id, k1, k2, amp, settleN, measN, timeoutSec, maxRetries)
%   sfra_comm('close', sp)
%
% 对应 DSP 端协议 (APP/sfra.c):
%   下行: "P\n" | "S\n" | "M,<id>,<k1>,<k2>,<amp>,<settleN>,<measN>\n"
%   上行: "OK,SFRA\r\n" | "OK,STOP\r\n" | "R,<id>,<XI>,<XQ>,<YI>,<YQ>\r\n" | "E,<id>,<code>\r\n"

    switch lower(char(action))
        case 'open'
            varargout{1} = comm_open(varargin{:});
        case 'ping'
            varargout{1} = comm_ping(varargin{:});
        case 'stop'
            comm_stop(varargin{:});
        case 'measure'
            varargout{1} = comm_measure(varargin{:});
        case 'close'
            comm_close(varargin{:});
        otherwise
            error('sfra_comm:UnknownAction', 'Unknown action "%s".', char(action));
    end
end

function sp = comm_open(portName, baudRate)
% 打开串口并配置行结束符（读按 CR/LF，写按 LF）。
    if nargin < 2 || isempty(baudRate)
        baudRate = 115200;
    end
    sp = serialport(char(portName), baudRate, ...
        'DataBits', 8, 'Parity', 'none', 'StopBits', 1, 'Timeout', 2.0);
    configureTerminator(sp, 'CR/LF', 'LF');
    flush(sp);
end

function ok = comm_ping(sp)
% 发送握手指令 "P" 并核对回复 "OK,SFRA"。
    ok = false;
    flush(sp);
    sp.Timeout = 1.5;

    for attempt = 1:3
        writeline(sp, 'P');
        tStart = tic;
        while toc(tStart) < 1.5
            line = safe_readline(sp);
            if isempty(line)
                break;
            end
            if strcmp(line, 'OK,SFRA')
                ok = true;
                return;
            end
        end
        pause(0.05);
        flush(sp);
    end
end

function comm_stop(sp)
% 发送立即停止指令 "S" 撤销扰动注入，并尽量消费 "OK,STOP" 回复。
    if isempty(sp) || ~isvalid(sp)
        return;
    end
    sp.Timeout = 0.5;
    writeline(sp, 'S');
    tStart = tic;
    while toc(tStart) < 0.5
        line = safe_readline(sp);
        if isempty(line) || strcmp(line, 'OK,STOP')
            return;
        end
    end
end

function pt = comm_measure(sp, id, k1, k2, amp, settleN, measN, timeoutSec, maxRetries)
% 下发单频点测量指令并等待匹配的 "R,<id>,<XI>,<XQ>,<YI>,<YQ>" 回复，支持自动重试。
    if nargin < 9 || isempty(maxRetries)
        maxRetries = 2;
    end

    cmd = sprintf('M,%d,%.7e,%.7e,%.6g,%u,%u', ...
        round(id), k1, k2, amp, uint32(settleN), uint32(measN));
    if strlength(cmd) >= 95
        error('sfra_comm:CmdTooLong', 'Command length (%d) exceeds DSP 95-byte limit.', strlength(cmd));
    end

    lastErr = '';
    for attempt = 0:maxRetries
        flush(sp);
        sp.Timeout = timeoutSec;
        writeline(sp, cmd);

        tStart = tic;
        while toc(tStart) < timeoutSec
            line = safe_readline(sp);
            if isempty(line)
                lastErr = sprintf('Timeout (%.2f s) waiting for id=%d', timeoutSec, id);
                break;
            end

            % 1. 检查 DSP 主动上报的参数错误帧 E,<id>,<code>
            if startsWith(line, 'E,')
                [errId, errCode] = parse_error_line(line);
                errMsg = decode_error_code(errCode);
                if errCode == 2 || errCode == 3
                    % 参数本身非法，无需重试，直接抛出错误
                    error('sfra_comm:DspParamError', ...
                        'DSP rejected id=%d (rxId=%d) with code=%d (%s). Cmd: %s', ...
                        id, errId, errCode, errMsg, cmd);
                else
                    % 格式错可能由串口噪声引起，记录后进入重试
                    lastErr = sprintf('DSP format error "%s" for id=%d', line, id);
                    break;
                end
            end

            % 2. 解析测量完成结果帧 R,<id>,<XI>,<XQ>,<YI>,<YQ>
            if startsWith(line, 'R,')
                [ok, rxId, xi, xq, yi, yq] = parse_result_line(line);
                if ok && (rxId == id)
                    pt = struct('id', rxId, 'XI', xi, 'XQ', xq, 'YI', yi, 'YQ', yq, 'retries', attempt);
                    return;
                elseif ok
                    lastErr = sprintf('Frame id mismatch: expected %d, got %d', id, rxId);
                else
                    lastErr = sprintf('Malformed result line: "%s"', line);
                end
            end
        end

        % 本次失败：先发 S 清理 DSP 注入状态再重试
        if attempt < maxRetries
            fprintf('  [WARN] id=%d attempt %d/%d failed (%s); sending STOP and retrying...\n', ...
                id, attempt + 1, maxRetries + 1, lastErr);
            comm_stop(sp);
            pause(0.05);
        end
    end

    comm_stop(sp);
    error('sfra_comm:MeasureFailed', ...
        'Frequency point id=%d failed after %d retries. Last error: %s', ...
        id, maxRetries, lastErr);
end

function comm_close(sp)
% 安全关闭串口（供 onCleanup 调用）：先发 STOP 停止扰动再释放句柄，绝不抛异常。
    try
        if ~isempty(sp) && isvalid(sp)
            comm_stop(sp);
            flush(sp);
            delete(sp);
        end
    catch
        % onCleanup 路径静默容错，确保主异常信息不被覆盖
    end
end

function line = safe_readline(sp)
% 安全读取一行并去除首尾空白；超时时返回空字符向量且不刷屏警告。
    warnState = warning('off', 'serialport:serialport:ReadlineWarning');
    restoreWarn = onCleanup(@() warning(warnState));
    try
        raw = readline(sp);
        line = strtrim(char(raw));
    catch
        line = '';
    end
    clear restoreWarn;
end

function [ok, rxId, xi, xq, yi, yq] = parse_result_line(line)
% 解析 "R,<id>,<XI>,<XQ>,<YI>,<YQ>"。
    ok = false;
    rxId = -1; xi = NaN; xq = NaN; yi = NaN; yq = NaN;
    vals = sscanf(line, 'R,%d,%f,%f,%f,%f');
    if numel(vals) == 5 && all(isfinite(vals))
        ok   = true;
        rxId = vals(1);
        xi   = vals(2);
        xq   = vals(3);
        yi   = vals(4);
        yq   = vals(5);
    end
end

function [errId, errCode] = parse_error_line(line)
% 解析 "E,<id>,<code>"。
    errId = 0; errCode = 0;
    vals = sscanf(line, 'E,%d,%d');
    if numel(vals) >= 2
        errId   = vals(1);
        errCode = vals(2);
    end
end

function msg = decode_error_code(code)
% 将 DSP 错误码映射为可读说明。
    switch code
        case 1
            msg = 'FORMAT_ERROR';
        case 2
            msg = 'STEP_K1_K2_OUT_OF_RANGE';
        case 3
            msg = 'MEASN_IS_ZERO';
        otherwise
            msg = 'UNKNOWN_ERROR';
    end
end
