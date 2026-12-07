%% tune_ekf.m
% Q/R sweep for the EKF: scales the noise the filter ASSUMES and measures
% accuracy (RMS) and consistency (normalized error, NIS).
%   Q sweep: ekf_sig_v, ekf_sig_w, ekf_sig_b multiplied by alpha
%   R sweep: ekf_sig_pos multiplied by beta (true sensor noise sig_pos unchanged)
% The model itself is not changed: values are passed with SimulationInput.
%
% Usage:  tune_ekf          (about 10 simulations, saves images/ekf_tuning.png)

mdl = 'mobile_robot_model';
init_robot;
qScale = [0.1 0.3 1 3 10];
rScale = [0.3 0.5 1 2 3];

% 95 % band for the mean NIS (2-D measurement, measurements after t = 5 s)
N = numel((5 + Ts_pos):Ts_pos:60);
nisBand = chi2band(N, 2);

fprintf('\nEKF Q/R sweep (t > 5 s). Consistent: NIS in [%.2f, %.2f], normalized error ~ 1\n', nisBand);
fprintf('%-10s %8s %8s %6s %6s %6s %6s  %s\n', 'case', 'pos RMS', 'th RMS', 'e_x', 'e_y', 'e_th', 'NIS', 'NIS test');

resQ = runSweep(mdl, 'Q', qScale, ekf_sig_v, ekf_sig_w, ekf_sig_b, ekf_sig_pos, Ts_pos, nisBand);
resR = runSweep(mdl, 'R', rScale, ekf_sig_v, ekf_sig_w, ekf_sig_b, ekf_sig_pos, Ts_pos, nisBand);

%% Figure
f = figure('Name', 'EKF Q/R tuning', 'Position', [100 100 1000 650]);
grey = [0.6 0.6 0.6];
sets = {resQ, qScale, 'Q scale \alpha'; resR, rScale, 'R scale \beta'};
for c = 1:2
    res = sets{c,1}; sc = sets{c,2};
    subplot(2,2,c)
    semilogx(sc, [res.nis], 'o-', 'LineWidth', 1.4); hold on
    yline(nisBand(1), '--', 'Color', grey); yline(nisBand(2), '--', 'Color', grey); yline(2, ':', 'Color', grey)
    hold off; grid on; set(gca, 'YScale', 'log')
    ylim([min([res.nis nisBand(1)])*0.8, max([res.nis nisBand(2)])*1.25]); xticks(sc)
    xlabel(sets{c,3}); ylabel('mean NIS'); title(['NIS vs. ' sets{c,3} ' (dashed: 95% band)'])
    subplot(2,2,c+2)
    semilogx(sc, [res.posRMS], 'o-', sc, [res.thRMS], 's-', 'LineWidth', 1.4); grid on; xticks(sc)
    xlabel(sets{c,3}); ylabel('RMS'); legend('position [m]', '\theta [rad]', 'Location', 'best')
    title(['Accuracy vs. ' sets{c,3}])
end
imgDir = fullfile(pwd, 'images');
if ~isfolder(imgDir), mkdir(imgDir); end
exportgraphics(f, fullfile(imgDir, 'ekf_tuning.png'), 'Resolution', 150)
fprintf('Saved images/ekf_tuning.png\n');

%% Local functions
function res = runSweep(mdl, which, scales, sv, sw, sb, sp, Ts_pos, band)
res = struct([]);
for k = 1:numel(scales)
    in = Simulink.SimulationInput(mdl);
    if which == 'Q'
        in = in.setVariable('ekf_sig_v', scales(k)*sv) ...
               .setVariable('ekf_sig_w', scales(k)*sw) ...
               .setVariable('ekf_sig_b', scales(k)*sb);
    else
        in = in.setVariable('ekf_sig_pos', scales(k)*sp);
    end
    out = sim(in);
    m = runMetrics(out, Ts_pos);
    if m.nis > band(2), verdict = 'overconfident';
    elseif m.nis < band(1), verdict = 'too cautious';
    else, verdict = 'ok';
    end
    fprintf('%-10s %8.3f %8.3f %6.2f %6.2f %6.2f %6.2f  %s\n', sprintf('%s x%g', which, scales(k)), ...
        m.posRMS, m.thRMS, m.neX, m.neY, m.neTh, m.nis, verdict);
    if isempty(res), res = m; else, res(end+1) = m; end %#ok<AGROW>
end
end

function m = runMetrics(out, Ts_pos)
tg = out.robotState.Time; X = toNk(out.robotState, 3);
E  = interp1(out.ekfPose.Time, toNk(out.ekfPose, 3), tg, 'previous', 'extrap');
P  = interp1(out.ekfP.Time,    toNk(out.ekfP, 3),    tg, 'previous', 'extrap');
d = X - E; d(:,3) = atan2(sin(d(:,3)), cos(d(:,3)));
k = tg > 5;
m.posRMS = sqrt(mean(sum(d(k,1:2).^2, 2)));
m.thRMS  = sqrt(mean(d(k,3).^2));
ne = d(k,:).^2 ./ P(k,:);                % normalized error squared per state
m.neX = mean(ne(:,1)); m.neY = mean(ne(:,2)); m.neTh = mean(ne(:,3));
tn = out.ekfNIS.Time; nv = squeeze(out.ekfNIS.Data);
tmeas = (5 + Ts_pos):Ts_pos:tn(end);
idx = arrayfun(@(t) find(tn >= t - 1e-9, 1), tmeas);   % NIS is held after each update
m.nis = mean(nv(idx));
end

function band = chi2band(N, dim)
% 95 % interval of the mean of N chi-square(dim) samples
band = [gammaincinv(0.025, N*dim/2), gammaincinv(0.975, N*dim/2)] * 2 / N;
end

function A = toNk(ts, n)
A = squeeze(ts.Data);
if size(A,1) == n && size(A,2) ~= n, A = A.'; end
end
