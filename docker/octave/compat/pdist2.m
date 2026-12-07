function [D, I] = pdist2(X, Y, metric, varargin)
% OSRR Octave compat: MATLAB-style pdist2 subset used by dslam
% (metrics 'euclidean', 'squaredeuclidean', 'cityblock'; option 'Smallest', K).
% Returns D (K x size(Y,1)) and I (indices into X), like MATLAB.
if nargin < 3, metric = 'euclidean'; end
X = double(X); Y = double(Y);
switch lower(metric)
  case {'squaredeuclidean', 'euclidean'}
    D = bsxfun(@plus, sum(X.^2, 2), sum(Y.^2, 2)') - 2 * (X * Y');
    D(D < 0) = 0;
    if strcmpi(metric, 'euclidean'), D = sqrt(D); end
  case 'cityblock'
    D = zeros(size(X, 1), size(Y, 1));
    for j = 1:size(Y, 1)
      D(:, j) = sum(abs(bsxfun(@minus, X, Y(j, :))), 2);
    end
  otherwise
    error('pdist2 (osrr compat): unsupported metric %s', metric);
end
K = [];
for k = 1:2:numel(varargin)
  if strcmpi(varargin{k}, 'Smallest'), K = varargin{k + 1}; end
end
if isempty(K)
  I = [];
  return;
end
if isempty(X)
  D = zeros(0, size(Y, 1)); I = zeros(0, size(Y, 1));
  return;
end
[D, I] = sort(D, 1, 'ascend');
K = min(K, size(D, 1));
D = D(1:K, :); I = I(1:K, :);
end
