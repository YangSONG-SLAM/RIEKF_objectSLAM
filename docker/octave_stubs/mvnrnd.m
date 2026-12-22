% mvnrnd - stand-in for the MATLAB Statistics Toolbox function (base Octave has none).
% Returns n rows drawn from N(mu, sigma); mu is a 1 x d row vector.
function r = mvnrnd(mu, sigma, n)
  r = repmat(mu, n, 1) + randn(n, numel(mu)) * chol(sigma);
end
