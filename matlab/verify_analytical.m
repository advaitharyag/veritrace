function verify_analytical(ac_csv, tran_csv)
%VERIFY_ANALYTICAL  Closed-form check for the 01_rc_divider simulation.
%   Circuit: Vin -- R1 (10k) -- Vout -- (R2 (20k) || C (100n)) -- GND,
%   Vin = 5 V DC.  The exact transfer function is
%       H(jw) = G0 / (1 + j*w*Rth*C)
%   with G0 = R2/(R1+R2) = 2/3, Rth = R1||R2 = 6666.67 ohm and a corner at
%   fc = 1/(2*pi*Rth*C) = 238.732 Hz, so Vout settles at 3.3333 V DC.
%
%   verify_analytical() reads out/01_rc_divider/sim_ac.csv and
%   out/01_rc_divider/sim_tran.csv.  Pass explicit paths to check another
%   run: verify_analytical(ac_csv, tran_csv).
%
%   CSV columns written by the VeriTrace exporter:
%       sim_ac.csv    freq_hz, <net>_mag_db, <net>_phase_deg
%       sim_tran.csv  time_s, <net>_v
%
%   Raises an error when a file is missing or when the magnitude, phase,
%   -3 dB crossing or settled DC value deviates from the analytical model
%   by more than 0.5 %.

R1 = 10e3;
R2 = 20e3;
C = 100e-9;
Vin = 5.0;
out_net = 'vout';
tol = 0.005;

G0 = R2 / (R1 + R2);
Rth = R1 * R2 / (R1 + R2);
fc = 1 / (2 * pi * Rth * C);
vout_dc = G0 * Vin;

if nargin < 1
    ac_csv = fullfile('out', '01_rc_divider', 'sim_ac.csv');
end
if nargin < 2
    tran_csv = fullfile('out', '01_rc_divider', 'sim_tran.csv');
end

if ~isfile(ac_csv)
    error('verify_analytical:missingAc', ...
          ['AC export not found: %s\nRun the AC sweep and export first ' ...
           'or pass the CSV path explicitly.'], ac_csv);
end

T = readtable(ac_csv);
mag_col = [out_net '_mag_db'];
ph_col = [out_net '_phase_deg'];
if ~ismember(mag_col, T.Properties.VariableNames) || ...
   ~ismember(ph_col, T.Properties.VariableNames)
    error('verify_analytical:badColumns', ...
          'Expected columns "%s" and "%s" in %s', mag_col, ph_col, ac_csv);
end
freq = T.freq_hz;
mag_db = T.(mag_col);
phase_deg = T.(ph_col);
if numel(freq) < 2
    error('verify_analytical:tooFewPoints', ...
          'AC export %s has fewer than two frequency points', ac_csv);
end

w = 2 * pi * freq;
H = G0 ./ (1 + 1i * w * Rth * C);
mag_sim = 10 .^ (mag_db / 20);
mag_ref = abs(H);
rel_err = abs(mag_sim - mag_ref) ./ mag_ref;
phase_err = abs(mod(phase_deg - angle(H) * 180 / pi + 180, 360) - 180);
max_rel = max(rel_err);
max_ph = max(phase_err);

fprintf('AC magnitude: max relative error %.5f %% (limit %.1f %%)\n', ...
        max_rel * 100, tol * 100);
fprintf('AC phase:     max error %.4f deg\n', max_ph);

% -3 dB crossing from the simulated curve, interpolated in log frequency
target = G0 / sqrt(2);
idx = find(mag_sim(1:end-1) >= target & mag_sim(2:end) < target, 1, 'first');
if isempty(idx)
    error('verify_analytical:noCutoff', ...
          'simulated response never crosses the -3 dB point in %s', ac_csv);
end
logf = interp1(mag_sim(idx:idx+1), log(freq(idx:idx+1)), target, 'linear');
fc_sim = exp(logf);
fc_err = abs(fc_sim - fc) / fc;
fprintf('Cutoff:       simulated %.3f Hz, analytical %.3f Hz, error %.4f %%\n', ...
        fc_sim, fc, fc_err * 100);

if ~isfile(tran_csv)
    error('verify_analytical:missingTran', ...
          ['Transient export not found: %s\nRun the transient analysis ' ...
           'and export first or pass the CSV path explicitly.'], tran_csv);
end
T2 = readtable(tran_csv);
v_col = [out_net '_v'];
if ~ismember(v_col, T2.Properties.VariableNames)
    error('verify_analytical:badTranColumns', ...
          'Expected column "%s" in %s', v_col, tran_csv);
end
v = T2.(v_col);
if numel(v) < 10
    error('verify_analytical:shortTran', ...
          'transient export %s has fewer than ten samples', tran_csv);
end
v_settled = mean(v(end-9:end));
dc_err = abs(v_settled - vout_dc) / vout_dc;
fprintf('DC settled:   simulated %.5f V, analytical %.5f V, error %.4f %%\n', ...
        v_settled, vout_dc, dc_err * 100);

if max_rel > tol
    error('verify_analytical:magMismatch', ...
          'magnitude error %.4f %% exceeds %.1f %%', max_rel * 100, tol * 100);
end
if max_ph > 1.0
    error('verify_analytical:phaseMismatch', ...
          'phase error %.4f deg exceeds 1.0 deg', max_ph);
end
if fc_err > tol
    error('verify_analytical:cutoffMismatch', ...
          'cutoff error %.4f %% exceeds %.1f %%', fc_err * 100, tol * 100);
end
if dc_err > tol
    error('verify_analytical:dcMismatch', ...
          'DC settled error %.4f %% exceeds %.1f %%', dc_err * 100, tol * 100);
end

fprintf('verify_analytical: PASS (all deviations within %.1f %%)\n', tol * 100);
end
