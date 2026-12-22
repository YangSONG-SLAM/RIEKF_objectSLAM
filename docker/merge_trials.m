% Averages the per-trial curves FIRST..LAST and compares them with Table I.
first = str2double(getenv('FIRST'));
last = str2double(getenv('LAST'));
work = getenv('WORK_DIR');
filters = {'Std', 'RI', 'Ideal'};
m = last - first + 1;
for k = first:last
  s = load(fullfile(work, sprintf('trial_%04d.mat', k)));
  if k == first
    M = s.M; E = s.E;
    for f = filters
      M.(f{1}) = structfun(@(x) x / m, M.(f{1}), 'UniformOutput', false);
      E.(f{1}) = structfun(@(x) x / m, E.(f{1}), 'UniformOutput', false);
    end
  else
    for f = filters
      for q = fieldnames(s.M.(f{1}))'
        M.(f{1}).(q{1}) += s.M.(f{1}).(q{1}) / m;
      end
      for q = fieldnames(s.E.(f{1}))'
        E.(f{1}).(q{1}) += s.E.(f{1}).(q{1}) / m;
      end
    end
  end
end
save('-binary', fullfile(work, 'merged.mat'), 'M', 'E');

% Table I of the paper, columns Std-EKF, RI-EKF, Ideal-EKF
rmse_rows = {'RobotRotation', 'RobotPosition', 'FeatureRotation', 'FeaturePosition'};
rmse_paper = [0.0919 0.0851 0.0719; 0.1363 0.1306 0.1215; ...
              0.0271 0.0231 0.0134; 0.0365 0.0343 0.0307];
rmse_div = [1 1 6 6];             % Table I divides the feature RMSE by the 6 features
nees_rows = {'RobotRotation', 'RobotPosition', 'RobotPose', ...
             'FeatureRotation', 'FeaturePosition', 'FeaturePose'};
nees_paper = [1.5623 1.0622 0.9852; 1.2711 1.0304 1.0560; 1.3435 1.0592 1.0279; ...
              3.5999 1.1539 0.9091; 1.3457 0.9990 1.0378; 2.3425 1.0849 0.9981];

% Table I matches the time average of the curves in Fig. 2, not their last point
rmse = zeros(4, 3); rmse_last = rmse;
nees = zeros(6, 3); nees_last = nees;
for j = 1:3
  for r = 1:4
    c = sqrt(M.(filters{j}).(rmse_rows{r})) / rmse_div(r);
    rmse(r, j) = mean(c); rmse_last(r, j) = c(end);
  end
  for r = 1:6
    c = E.(filters{j}).(nees_rows{r});
    nees(r, j) = mean(c); nees_last(r, j) = c(end);
  end
end

function show(name, rows, ours, final, paper)
  printf('\n%s: average over all time steps (paper Table I) [ours at the last step]\n', name);
  printf('%-16s %-28s %-28s %-28s\n', '', 'Std-EKF', 'RI-EKF', 'Ideal-EKF');
  for r = 1:numel(rows)
    printf('%-16s', rows{r});
    for j = 1:3
      printf(' %.4f (%.4f) [%.4f]    ', ours(r, j), paper(r, j), final(r, j));
    end
    printf('\n');
  end
end
printf('Trials %d-%d (m = %d), %d time steps\n', first, last, m, numel(M.RI.RobotRotation));
show('RMSE (rad, m)', rmse_rows, rmse, rmse_last, rmse_paper);
show('NEES', nees_rows, nees, nees_last, nees_paper);

dr = abs(rmse ./ rmse_paper - 1);
dn = abs(nees ./ nees_paper - 1);
c1 = all(dr(:) <= 0.20);
c2 = all(dn(:) <= 0.25);
c3 = all(rmse(:, 1) > rmse(:, 2) & rmse(:, 2) > rmse(:, 3));
c4 = all(nees(:, 1) > nees(:, 2));
word = {'FAIL', 'PASS'};
printf('\n[check 1] RMSE within 20 %% of Table I: largest difference %.1f %%, %d of 12 within: %s\n', ...
       100 * max(dr(:)), sum(dr(:) <= 0.20), word{c1 + 1});
printf('[check 2] NEES within 25 %% of Table I: largest difference %.1f %%, %d of 18 within: %s\n', ...
       100 * max(dn(:)), sum(dn(:) <= 0.25), word{c2 + 1});
printf('[check 3] RMSE Std > RI > Ideal in all 4 rows: %s\n', word{c3 + 1});
printf('[check 4] NEES Std > RI in all 6 rows: %s\n', word{c4 + 1});
ok = c1 && c2 && c3 && c4;
printf('[demo] RESULT: %s\n', word{ok + 1});
exit(1 - ok);
