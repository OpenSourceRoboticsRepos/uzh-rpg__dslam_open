function save(varargin)
% OSRR Octave compat: Octave does not know MATLAB's HDF5 '-v7.3' MAT format.
% Map it to Octave's fast native binary format and forward to the builtin,
% evaluating in the caller's workspace so that variable names resolve.
args = varargin;
v73 = strcmp(args, '-v7.3');
if any(v73)
  args(v73) = {'-binary'};
end
quoted = cellfun(@(a) ['''' strrep(a, '''', '''''') ''''], args, ...
  'UniformOutput', false);
evalin('caller', ['builtin(''save'', ' strjoin(quoted, ', ') ');']);
end
