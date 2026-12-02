function [problem, options] = ddpack_vibration_case(quickMode)
%DDPACK_VIBRATION_CASE Standard weakly damped oscillator and initial controls.
problem = ddpack.problems.linearRegulation();
problem.tf = 40;
problem.dt = problem.tf/(3136+1.125);
problem.dynamics = PointMassDynamics([0, 1; -1, -0.10], [0; 0.20], [0; 0]);
options = ddpack.Options('Algorithm','free_time_pddp','MaxIterations',2400, ...
    'Alpha',0.2,'QuickMode',quickMode);

% The released MATLAB solver draws its starting controls internally. Rewind
% the stream after checking its actual sequence against the native fixture.
root = fileparts(fileparts(fileparts(mfilename('fullpath'))));
reference = readmatrix(fullfile(root,'experiments','standard_cases','vibration_initial_controls.csv'));
rng(4,'twister');
initial = [2*problem.u_max*rand(1,floor(problem.tf/problem.dt)-1)-problem.u_max,0];
assert(isequal(initial, reference), 'DDPACK vibration initial controls differ from the shared fixture.');
rng(4,'twister');
end
