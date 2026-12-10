function setup_paths()
%SETUP_PATHS  Add project folders to the MATLAB path and create output folders.
root = fileparts(mfilename('fullpath'));
addpath(genpath(fullfile(root, 'src')));
addpath(fullfile(root, 'scripts'));
addpath(fullfile(root, 'tests'));
for d = {fullfile(root,'results','figures'), fullfile(root,'results','data')}
    if ~exist(d{1}, 'dir'), mkdir(d{1}); end
end
end
