function data = read_arm_phase_dump(snapshotDir, showPlot)
%READ_ARM_PHASE_DUMP 查看 ARM 整圈粗采样、建模圈精采样和理论模板。
%   read_arm_phase_dump                     读取本脚本同目录的快照
%   data = read_arm_phase_dump("快照目录")    查看图形并返回数据
%   data = read_arm_phase_dump("快照目录", false) 只解包
%   在 CubeIDE 停在建模圈的 app.c KS_TIME_TEST_STOP() 后执行同目录的
%   dump_arm_phase.gdb。用法和各文件含义见脚本开头。
%   亦可读取旧命令导出的 template.bin / build_turn_T1.bin / build_turn_T2.bin。

if nargin < 1 || isempty(snapshotDir)
    snapshotDir = fileparts(mfilename('fullpath'));
end
if nargin < 2
    showPlot = true;
end
snapshotDir = char(snapshotDir);
metaPath = fullfile(snapshotDir, 'keyvars.txt');
meta = struct();
if isfile(metaPath)
    meta = readKeyvars(metaPath);
end
hasMeta = isfield(meta, 'PhaseDumpVersion');

data = struct('Meta', meta);
data.Template.U16 = readBin(snapshotDir, 'template.bin', 2);
if hasMeta
    if meta.PhaseDumpVersion ~= 1
        error('无法读取 PhaseDumpVersion=%g。', meta.PhaseDumpVersion);
    end
    if meta.TemplatePoints ~= numel(data.Template.U16) || ...
            ~(isfinite(meta.TemplateStepMm) && meta.TemplateStepMm > 0 && ...
              isfinite(meta.TemplateOriginMm))
        error('模板点数或物理坐标与 keyvars.txt 不符。');
    end
    if ~ismember(meta.Gates, [1 2]) || ~ismember(meta.GatePoints, 1:3000) || ...
            ~(isfinite(meta.FineStepMm) && meta.FineStepMm > 0)
        error('keyvars.txt 中的波门数、点数或精采样间距无效。');
    end
    if ~ismember(meta.CoarsePoints, [0 4000])
        error('keyvars.txt 中的粗采样点数无效。');
    end
    gatePoints = meta.GatePoints;
    gates = meta.Gates;
    data.Template.X = meta.TemplateOriginMm + (0:meta.TemplatePoints-1)' * meta.TemplateStepMm;
    data.FineX = (0:gatePoints-1)' * meta.FineStepMm;
    data.Template.XLabel = '模板物理坐标 (mm)';
    data.FineXLabel = '距本波门起点 (mm)';
    names = {'fs_t1.bin', 'fs_t2.bin'};
else
    if isfile(fullfile(snapshotDir, 'fs_t1.bin'))
        if ~isfile(metaPath)
            error('找不到 %s。请把它与同一快照的 bin 放在一起。', metaPath);
        end
        error('%s 中没有可解析的 PhaseDumpVersion。请检查 GDB 导出是否完成。', metaPath);
    end
    % 兼容上一版的手工导出，只有门1滤波波形，坐标按采样点显示。
    names = {'build_turn_T1.bin', 'build_turn_T2.bin'};
    one = readBin(snapshotDir, names{1}, 2);
    gatePoints = numel(one);
    gates = 1;
    data.Template.X = (0:numel(data.Template.U16)-1)';
    data.FineX = (0:gatePoints-1)';
    data.Template.XLabel = '模板点序号';
    data.FineXLabel = '波门内点序号';
end

data.Template.Normalized = data.Template.U16 / 65535;
data.FineRaw = [];
data.FineFiltered = nan(gatePoints, 2, gates);
for ch = 1:2
    raw = readBin(snapshotDir, names{ch}, 2);
    checkCount(raw, gatePoints * gates, names{ch});
    if hasMeta
        data.FineRaw(:, ch, :) = reshape(raw, gatePoints, 1, gates);
        for gate = 1:gates
            name = sprintf('filtered_g%d_t%d.bin', gate, ch);
            filtered = readBin(snapshotDir, name, 2);
            checkCount(filtered, gatePoints, name);
            data.FineFiltered(:, ch, gate) = filtered;
        end
    else
        data.FineFiltered(:, ch, 1) = raw;
    end
end
data.Coarse = [];
if hasMeta && meta.CoarsePoints > 0
    for ch = 1:2
        name = sprintf('round_t%d.bin', ch);
        samples = readBin(snapshotDir, name, 1);
        checkCount(samples, meta.CoarsePoints, name);
        if meta.Bipolar
            % 与 ARM 的 RSDATADEAL 一致，双极性原始字节转到 0~255 显示。
            samples = mod(samples + 128, 256);
        end
        data.Coarse(:, ch) = samples;
    end
end

if hasMeta
    fprintf('精采样圈号 %d，%d 个波门，每门 %d 点，%.7g mm/点\n', ...
        meta.FineTurn, gates, gatePoints, meta.FineStepMm);
    fprintf('模板 %d 点，C=%.5g mm，B=%.5g mm，方向=%d（1 前直边，2 后直边）\n', ...
        meta.TemplatePoints, meta.MarkC, meta.MarkB, meta.TemplateDirection);
    fprintf('本圈匹配有效=%d，第一路/第二路 Δ=%+.3f/%+.3f 点（分别看各路 Valid）\n', ...
        meta.MatchValid, meta.Delta1, meta.Delta2);
    if ~isempty(data.Coarse)
        fprintf('整圈粗采样计数 %d，T1=%s，T2=%s。粗采样独立刷新。\n', ...
            meta.RoundTurn, rgbName(meta.RoundRGB1), rgbName(meta.RoundRGB2));
    end
end
% 每个有效匹配使用 ARM 导出的交点和 Δ 固定相位，用同圈数据复算幅值和基线。
data.Fit = cell(gates, 2);
if hasMeta
    for gate = 1:gates
        for ch = 1:2
            match = matchIndex(meta, gate, ch);
            if match && meta.(sprintf('Valid%d', match))
                data.Fit{gate, ch} = replayFit(data, gate, ch, match);
            end
        end
    end
end
if showPlot
    drawSnapshot(data, gates, hasMeta);
end
end

function result = readKeyvars(path)
result = struct();
lines = splitlines(string(fileread(path)));
% CubeIDE 的 GDB/MI 日志会把同一行拆成多个 ~"..." 输出片段。
% 先恢复完整的控制台文本，再按字段解析。普通文本导出可直接解析。
consoleRecords = lines(startsWith(lines, '~"') & endsWith(lines, '"'));
if ~isempty(consoleRecords)
    chunks = cellfun(@jsondecode, cellstr(extractAfter(consoleRecords, 1)), ...
        'UniformOutput', false);
    lines = splitlines(string([chunks{:}]));
end
for k = 1:numel(lines)
    pair = regexp(char(lines(k)), '^\s*([A-Za-z]\w*)\s*=\s*(\S+)\s*$', 'tokens', 'once');
    if ~isempty(pair)
        if isfield(result, pair{1})
            error('keyvars.txt 中参数 %s 重复。', pair{1});
        end
        result.(pair{1}) = str2double(pair{2});
    end
end
end

function samples = readBin(folder, name, bytesPerPoint)
path = fullfile(folder, name);
file = dir(path);
if isempty(file) || file.isdir
    error('找不到 %s。请检查快照目录和导出是否完成。', path);
end
if file.bytes == 0 || mod(file.bytes, bytesPerPoint) ~= 0
    error('%s 的文件长度无效，文件可能未完整导出。', path);
end
[fid, message] = fopen(path, 'rb', 'ieee-le');
if fid < 0
    error('无法打开 %s（%s）。', path, message);
end
cleanup = onCleanup(@() fclose(fid)); %#ok<NASGU>
if bytesPerPoint == 1
    precision = 'uint8=>double';
else
    precision = 'uint16=>double';
end
samples = fread(fid, inf, precision);
checkCount(samples, file.bytes / bytesPerPoint, name);
end

function checkCount(samples, expected, name)
if numel(samples) ~= expected
    error('%s 有 %d 点，预期 %d 点。请确认文件来自同一次快照。', ...
        name, numel(samples), expected);
end
end

function drawSnapshot(data, gates, hasMeta)
meta = data.Meta;
if ~isempty(data.Coarse)
    figure('Name', 'ARM 整圈粗采样', 'Color', 'w');
    ax = axes();
    plot(ax, (0:size(data.Coarse, 1)-1)', data.Coarse);
    xlabel(ax, '整圈采样点序号');
    ylabel(ax, '粗采样值');
    title(ax, sprintf('最近一次整圈粗采样 | 计数 %d', meta.RoundTurn));
    legend(ax, ['T1 ' rgbName(meta.RoundRGB1)], ['T2 ' rgbName(meta.RoundRGB2)]);
    grid(ax, 'on');
end

figure('Name', 'ARM 精采样与理论模板', 'Color', 'w');
layout = tiledlayout(gates + 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
if hasMeta
    title(layout, sprintf('精采样圈号 %d | 匹配有效 %d', meta.FineTurn, meta.MatchValid));
end
for gate = 1:gates
    for ch = 1:2
        ax = nexttile(layout);
        hold(ax, 'on');
        if ~isempty(data.FineRaw)
            plot(ax, data.FineX, data.FineRaw(:, ch, gate), ...
                'Color', [0.55 0.60 0.65], 'DisplayName', '滤波前');
        end
        plot(ax, data.FineX, data.FineFiltered(:, ch, gate), ...
            'Color', [0 0.35 0.72], 'DisplayName', 'ARM 滤波后');
        if hasMeta
            fit = data.Fit{gate, ch};
            if ~isempty(fit)
                plot(ax, data.FineX, fit.WaveADC, '--', 'Color', [0.85 0.25 0.05], ...
                    'LineWidth', 1.6, 'DisplayName', '匹配模板（幅值复算）');
                xline(ax, fit.Leading50 * meta.FineStepMm, ':', '前沿 50%', 'HandleVisibility','off');
                xline(ax, fit.Trailing50 * meta.FineStepMm, ':', '后沿 50%', 'HandleVisibility','off');
            end
        end
        title(ax, sprintf('波门 %d · T%d', gate, ch));
        xlabel(ax, data.FineXLabel);
        ylabel(ax, '精采样值');
        legend(ax, 'show', 'Location', 'best');
        grid(ax, 'on');
    end
end
ax = nexttile(layout, [1 2]);
plot(ax, data.Template.X, data.Template.Normalized, 'LineWidth', 1.4);
title(ax, 'ARM 理论模板');
xlabel(ax, data.Template.XLabel);
ylabel(ax, '归一化幅值');
grid(ax, 'on');
end

function match = matchIndex(meta, gate, ch)
match = 0;
if meta.Gates == 1
    match = ch;
elseif ~ismember(meta.Arrange, [1 2])
    return;
elseif meta.FollowOther
    if ch ~= 1 + (meta.Arrange == 2)
        return;
    end
    match = 3 - gate; % 第二门减第一门
else
    if gate ~= 1 + (meta.Arrange == 1)
        return;
    end
    match = ch;
end
end

function fit = replayFit(data, gate, ch, match)
% 对应 ks_phase_template.c 的 template_edge_mm、sample_template 和 fit_phase。
% 横向位置已由 ARM 选定。后直边按固件约定反向计算，再恢复波门坐标。
m = data.Meta;
shape = data.Template.U16;
signal = data.FineFiltered(:,ch,gate);
peak = max([signal; data.FineRaw(1,ch,gate)]);
point = (0:numel(signal)-1)';
fit.Leading50 = m.(sprintf('Leading%d',match));
fit.Trailing50 = m.(sprintf('Trailing%d',match));
fit.Delta = m.(sprintf('Delta%d',match));
reverse = m.TemplateDirection == 2;
edge = fit.Leading50;
delta = fit.Delta;
if reverse
    signal = flipud(signal);
    shape = flipud(shape);
    edge = point(end) - fit.Trailing50;
    delta = -delta;
end
fraction = [0.1 0.5 0.9];
edgeMm = zeros(size(fraction));
for k = 1:numel(fraction)
    level = 65535 * fraction(k);
    j = find(shape >= level,1);
    if isempty(j) || j == 1
        error('模板的直边缺少 %.0f%% 交点。',100*fraction(k));
    end
    part = (level-shape(j-1))/(shape(j)-shape(j-1));
    edgeMm(k) = m.TemplateOriginMm + (j-2+part)*m.TemplateStepMm;
end
matchedOrigin = edge - edgeMm(2)/m.FineStepMm;
coarseOrigin = matchedOrigin - delta;
window = point >= coarseOrigin+edgeMm(1)/m.FineStepMm-60 & ...
         point <= coarseOrigin+edgeMm(3)/m.FineStepMm+15;
u = (point-matchedOrigin)*m.FineStepMm;
depth = round(interp1(data.Template.X,shape,u,'linear',0))/65535;
depth(u <= data.Template.X(1) | u >= data.Template.X(end)) = 0;
r = depth(window);
y = signal(window);
if numel(y)<12 || peak<=0 || max(r)==min(r)
    error('波门 %d T%d 的快照无法复原拟合窗口。',gate,ch);
end
% 与固件相同的4轮加权直线拟合。使用带符号幅值可同时表达正、反极性。
anchor = y(1);
y = y-anchor;
w = ones(size(y));
for k=1:4
    sw=sum(w); sr=sum(w.*r); srr=sum(w.*r.*r);
    sy=sum(w.*y); sry=sum(w.*r.*y);
    det=sw*srr-sr*sr;
    amp=(sw*sry-sr*sy)/det;
    base=(srr*sy-sr*sry)/det;
    residual=y-base-amp*r;
    w=1./(1+(residual*10/peak).^2);
end
fit.BaselineADC = anchor+base;
fit.AmplitudeADC = amp;
fit.WaveADC = fit.BaselineADC + amp*depth;
fit.Window = window;
if reverse
    fit.WaveADC = flipud(fit.WaveADC);
    fit.Window = flipud(window);
end
fit.WindowRMSE = sqrt(mean(residual.^2));
fprintf('波门%d T%d | Δ=%+.2f 点 | 复算基线 %.1f，幅值 %+.1f ADC | 拟合窗口 RMSE %.1f ADC\n',...
    gate,ch,fit.Delta,fit.BaselineADC,fit.AmplitudeADC,fit.WindowRMSE);
end

function name = rgbName(code)
channels = 'RGB';
name = channels(code + 1);
end
