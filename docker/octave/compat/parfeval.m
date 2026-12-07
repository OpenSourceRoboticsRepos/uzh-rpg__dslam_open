function future = parfeval(pool, fcn, nout, varargin)
% OSRR Octave compat: Octave has no Parallel Computing Toolbox. The function is
% executed synchronously; its wall-clock duration is stored so that the
% overridden manageAsyncGaussSeidel.m can report the future as 'running' until
% the simulated (dataset) clock has advanced by that duration, emulating the
% asynchronous distributed optimisation of the original MATLAB code.
global OSRR_SIM_TIME
if isempty(OSRR_SIM_TIME), OSRR_SIM_TIME = 0; end
future.launch_time = OSRR_SIM_TIME;
t = tic;
future.Error = [];
future.Diary = '';
future.OutputArguments = cell(1, nout);
try
  [future.OutputArguments{1:nout}] = fcn(varargin{:});
catch err
  future.Error = err;
end
future.duration = toc(t);
future.ready_time = future.launch_time + future.duration;
future.State = 'finished';
end
