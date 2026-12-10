function run_iac2e2
%RUN_IAC2E2 Run all seven rigid-contact cases and generate both paper figures.
root = fileparts(mfilename('fullpath'));
originalPath = path;
cleanup = onCleanup(@() path(originalPath));
addpath(fullfile(root,'src'));
disp(iac2e2_simulation());
status = system(sprintf('python3 "%s"',fullfile(root,'scripts','make_figures.py')));
assert(status == 0,'Figure generation failed. Check Python and LaTeX dependencies.');
end
