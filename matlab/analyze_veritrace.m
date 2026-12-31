function analyze_veritrace(project_dir)
%ANALYZE_VERITRACE  Plot VeriTrace simulation exports.
%   analyze_veritrace() reads from out/01_rc_divider.  Pass a project
%   output directory to analyze another design:
%       analyze_veritrace(fullfile('out', 'pwm_test'))
%
%   Expected CSV files in <project_dir>, written by the VeriTrace exporter:
%       sim_ac.csv       freq_hz, <net>_mag_db, <net>_phase_deg ...
%       sim_tran.csv     time_s, <net>_v ...
%       cosim_mixed.csv  time_s, <digital signal>..., <net>_v ... (optional)
%       thermal_grid.csv x_m, y_m, temp_c   (optional, rows x-fastest)
%
%   Figures:
%     1  Bode magnitude and phase for every AC net
%     2  single-sided FFT of the first transient net
%     3  transient overlay of analog nets and digital co-sim signals
%     4  PCB thermal heatmap from the 2D thermal kernel output
%
%   Raises an error when sim_ac.csv or sim_tran.csv is missing; the
%   optional mixed-signal and thermal files are reported and skipped.

if nargin < 1
    project_dir = fullfile('out', '01_rc_divider');
end

ac_csv = fullfile(project_dir, 'sim_ac.csv');
tran_csv = fullfile(project_dir, 'sim_tran.csv');
mixed_csv = fullfile(project_dir, 'cosim_mixed.csv');
thermal_csv = fullfile(project_dir, 'thermal_grid.csv');

if ~isfile(ac_csv)
    error('analyze_veritrace:missingAc', ...
          ['AC export not found: %s\nRun the AC sweep and export first.'], ac_csv);
end
if ~isfile(tran_csv)
    error('analyze_veritrace:missingTran', ...
          ['Transient export not found: %s\nRun the transient analysis ' ...
           'and export first.'], tran_csv);
end

% ---- 1. Bode magnitude and phase ----
A = readtable(ac_csv);
freq = A.freq_hz;
anames = A.Properties.VariableNames;
mag_vars = anames(~cellfun('isempty', regexp(anames, '_mag_db$', 'once')));
ph_vars = anames(~cellfun('isempty', regexp(anames, '_phase_deg$', 'once')));
if isempty(mag_vars)
    error('analyze_veritrace:badAc', 'no <net>_mag_db columns in %s', ac_csv);
end

figure('Name', 'Bode', 'NumberTitle', 'off');
subplot(2, 1, 1);
hold on;
for k = 1:numel(mag_vars)
    semilogx(freq, A.(mag_vars{k}), 'LineWidth', 1.5);
end
grid on;
ylabel('Magnitude (dB)');
title(sprintf('Bode - %s', project_dir), 'Interpreter', 'none');
legend(strrep(mag_vars, '_mag_db', ''), 'Interpreter', 'none', ...
       'Location', 'best');
hold off;
subplot(2, 1, 2);
hold on;
for k = 1:numel(ph_vars)
    semilogx(freq, A.(ph_vars{k}), 'LineWidth', 1.5);
end
grid on;
xlabel('Frequency (Hz)');
ylabel('Phase (deg)');
if ~isempty(ph_vars)
    legend(strrep(ph_vars, '_phase_deg', ''), 'Interpreter', 'none', ...
           'Location', 'best');
end
hold off;

% ---- 2. FFT spectrum of the first transient net ----
S = readtable(tran_csv);
t = S.time_s;
tnames = S.Properties.VariableNames;
v_vars = tnames(~cellfun('isempty', regexp(tnames, '_v$', 'once')));
if isempty(v_vars)
    error('analyze_veritrace:badTran', 'no <net>_v columns in %s', tran_csv);
end
v = S.(v_vars{1});
if numel(t) < 4
    error('analyze_veritrace:shortTran', ...
          'transient export %s has fewer than four samples', tran_csv);
end
dt = median(diff(t));
if dt <= 0
    error('analyze_veritrace:badTime', ...
          'transient time column in %s is not increasing', tran_csv);
end
n = numel(v);
x = v - mean(v);
Y = abs(fft(x)) * (2 / n);
f = (0:floor(n / 2)) * (1 / (dt * n));
Y = Y(1:numel(f));

figure('Name', 'FFT', 'NumberTitle', 'off');
plot(f, Y, 'LineWidth', 1.5);
grid on;
xlabel('Frequency (Hz)');
ylabel('Amplitude (V)');
title(sprintf('FFT of %s', strrep(v_vars{1}, '_v', '')), 'Interpreter', 'none');

% ---- 3. Transient overlay (analog nets and digital co-sim signals) ----
figure('Name', 'Transient', 'NumberTitle', 'off');
hold on;
labels = {};
for k = 1:numel(v_vars)
    plot(t, S.(v_vars{k}), 'LineWidth', 1.5);
    labels{end+1} = strrep(v_vars{k}, '_v', ''); %#ok<AGROW>
end
if isfile(mixed_csv)
    M = readtable(mixed_csv);
    tm = M.time_s;
    mnames = M.Properties.VariableNames;
    is_dig = true(size(mnames));
    for k = 1:numel(mnames)
        nm = mnames{k};
        if strcmp(nm, 'time_s')
            is_dig(k) = false;
        elseif numel(nm) >= 2 && strcmp(nm(end-1:end), '_v')
            is_dig(k) = false;
        end
    end
    dig = mnames(is_dig);
    for k = 1:numel(dig)
        plot(tm, M.(dig{k}), '--', 'LineWidth', 1.2);
        labels{end+1} = dig{k}; %#ok<AGROW>
    end
else
    fprintf('analyze_veritrace: no mixed-signal export at %s, plotting analog only\n', ...
            mixed_csv);
end
grid on;
xlabel('Time (s)');
ylabel('Voltage (V) / logic level');
title(sprintf('Transient - %s', project_dir), 'Interpreter', 'none');
if ~isempty(labels)
    legend(labels, 'Interpreter', 'none', 'Location', 'best');
end
hold off;

% ---- 4. PCB thermal heatmap ----
if isfile(thermal_csv)
    G = readtable(thermal_csv);
    ux = unique(G.x_m);
    uy = unique(G.y_m);
    if numel(ux) * numel(uy) ~= numel(G.temp_c)
        error('analyze_veritrace:badThermal', ...
              '%s does not hold a complete x-fastest grid', thermal_csv);
    end
    Z = reshape(G.temp_c, numel(ux), numel(uy)).';
    figure('Name', 'Thermal', 'NumberTitle', 'off');
    contourf(ux * 1000, uy * 1000, Z, 20, 'LineStyle', 'none');
    colorbar;
    colormap(parula);
    xlabel('x (mm)');
    ylabel('y (mm)');
    title(sprintf('Thermal - %s (max %.1f C)', project_dir, max(Z(:))), ...
          'Interpreter', 'none');
    axis equal tight;
else
    fprintf('analyze_veritrace: no thermal grid at %s, skipping heatmap\n', ...
            thermal_csv);
end
end
