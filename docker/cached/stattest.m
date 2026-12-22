% Same signature as Simulation/stattest.m, but returns the averages that
% docker/merge_trials.m already computed, so that the authors' main.m can draw
% its figures without running the 50 trials a second time.
function [MSE, NEES, MSE_Std, NEES_Std, MSE_Ideal, NEES_Ideal] = stattest(varargin)
  s = load(fullfile(getenv('WORK_DIR'), 'merged.mat'));
  MSE = s.M.RI;        NEES = s.E.RI;
  MSE_Std = s.M.Std;   NEES_Std = s.E.Std;
  MSE_Ideal = s.M.Ideal; NEES_Ideal = s.E.Ideal;
end
