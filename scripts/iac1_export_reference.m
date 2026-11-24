function iac1_export_reference(hmfcRoot, outputDir)
% Run the original rigid-contact MATLAB reference with its FR3 defaults.
addpath(fullfile(hmfcRoot,'src'));
r = iac1_simulation(struct('scenario','fr3_20deg','makePlots',false, ...
    'saveResults',false));
s = r.runs(1);
assert(r.allChecksPassed && s.kf == 0 && abs(s.barTheta(1)+pi/9) < 1e-12);
if ~exist(outputDir,'dir'), mkdir(outputDir); end
data = [s.t,s.position,s.velocity,s.reference,s.referenceVelocity,s.up,s.force, ...
        s.hatTheta,s.beta,s.barTheta,s.dhatTheta];
names = {'time_s','px_m','pz_m','vx_mps','vz_mps','pdx_m','pdz_m','vdx_mps','vdz_mps', ...
         'upx','upz','force_N','hat_theta_rad','beta_rad','bar_theta_rad','hat_rate_radps'};
writetable(array2table(data,'VariableNames',names),fullfile(outputDir,'iac1_ode.csv'));
fprintf('Exported %d MATLAB %s samples.\n',numel(s.t),version);
end
