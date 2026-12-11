%% Copyright 2026. AMS Advanced Air Mobility Sensors UG. All rights reserved.

function useMex = prepareWriteInputFileMex(useMex)
%prepareWriteInputFileMex Compile the MEX if needed, or disable it on failure.
    if useMex && exist('WriteInputFile', 'file') ~= 3
        try
            mexDirectory = fileparts(mfilename('fullpath'));
            sourceFile = fullfile(mexDirectory, 'WriteInputFile.c');

            if exist('OCTAVE_VERSION', 'builtin')
                mexFile = fullfile(mexDirectory, ['WriteInputFile.' mexext]);
                mex('-DMX_HAS_INTERLEAVED_COMPLEX=1', sourceFile, '-o', mexFile);
            else
                mex('-R2018a', '-outdir', mexDirectory, sourceFile);
            end
            rehash;
            if exist('WriteInputFile', 'file') ~= 3
                error('Compiled WriteInputFile MEX function was not found on the path.');
            end
        catch exception
            warning('WriteInputFile:MexCompilationFailed', ...
                'Failed to compile WriteInputFile MEX; using the MATLAB implementation instead: %s', exception.message);
            useMex = false;
        end
    end
end
