function startup_cov()
%STARTUP_COV Add the code tree to the MATLAB path.
addpath(genpath(fileparts(mfilename('fullpath'))));
end
