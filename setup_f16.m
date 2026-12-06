function root = setup_f16(rebuild)
%SETUP_F16 Add the student package paths and select its data-file folder.
% setup_f16(true) rebuilds the MEX using a configured C compiler.
if nargin < 1, rebuild = false; end
root = fileparts(mfilename('fullpath'));
modelFolder = fullfile(root,'model');
addpath(root,modelFolder,fullfile(root,'simulink'),...
    fullfile(root,'simulink','icons'),fullfile(root,'analysis'),...
    fullfile(root,'visualization'));
% The original C reader expects model_data/ below the current folder.
cd(root);
if rebuild
    clear nlplant
    mex('-R2017b','-outdir',modelFolder,fullfile(modelFolder,'nlplant.c'));
end
if exist('nlplant','file') ~= 3
    error('F16:Build','No plant binary for this platform. Run mex -setup C, then setup_f16(true).');
end
% Keep generated Simulink files outside the student distribution. This is
% conditional so the MATLAB-only example needs no Simulink installation.
if ~isempty(which('Simulink.fileGenControl')) && license('test','Simulink')
    cacheFolder = fullfile(tempdir,'F16Sim');
    Simulink.fileGenControl('set','CacheFolder',fullfile(cacheFolder,'cache'),...
        'CodeGenFolder',fullfile(cacheFolder,'codegen'),'createDir',true);
end
end
