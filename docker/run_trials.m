% Runs Monte-Carlo trials FIRST..LAST with the authors' stattest.m (one call per
% trial, m = 1) and stores the MSE and NEES curves of each trial.
% The averages over the trials equal one stattest call with m = LAST-FIRST+1,
% because stattest only sums squared errors and NEES divided by m.
% Trial k uses randn seed k, so the split over processes does not change results.
first = str2double(getenv('FIRST'));
last = str2double(getenv('LAST'));
work = getenv('WORK_DIR');
data = load('data.mat');
P0 = 0 * data.P0;                 % as main.m
ODOM_noise = 0.1^2 * eye(6);      % as main.m
OBSV_noise = 0.1^2 * eye(6);      % as main.m
for k = first:last
  t0 = tic;
  randn('state', k);
  [M.RI, E.RI, M.Std, E.Std, M.Ideal, E.Ideal] = stattest(data.Xstate_gt, data.U, ...
      data.z_expectation, data.z_expectation0, data.X0, P0, data.Index, ...
      data.T_steps, 1, ODOM_noise, OBSV_noise);
  save('-binary', fullfile(work, sprintf('trial_%04d.mat', k)), 'M', 'E');
  printf('[trial %d] %.1f s\n', k, toc(t0));
  fflush(stdout);
end
