function plot_handles = SOFOpt_lsimplot(system_model, input_signal, time, initial_state, varargin)
%SOFOPT_LSIMPLOT Portable MATLAB/Octave replacement for lsimplot.
%
%   SOFOpt_lsimplot(sys,u,t,x0) simulates SYS with lsim and plots every
%   output against time. U may be supplied as time-by-input (preferred) or
%   input-by-time (accepted for compatibility).

SOFOpt_require_control();

time = time(:);
if size(input_signal, 1) ~= numel(time) && size(input_signal, 2) == numel(time)
    input_signal = input_signal.';
end

if size(input_signal, 1) ~= numel(time)
    error('SOFOpt:InvalidSimulationInput', ...
        'The input signal must have one row for each time sample.');
end

[output, simulation_time] = lsim(system_model, input_signal, time, initial_state);
plot_handles = plot(simulation_time, output, varargin{:});
end
