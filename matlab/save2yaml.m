function save2yaml(stereoParams, outputDir, options)
%SAVE2YAML Export stereo calibration for ROS CameraInfo and dvrk_data.
    arguments
        stereoParams (1,1) stereoParameters
        outputDir (1,1) string = string(pwd)
        options.LeftName (1,1) string = "stereo_source_left"
        options.RightName (1,1) string = "stereo_source_right"
    end

    imageSize = stereoParams.CameraParameters1.ImageSize;
    validateattributes(imageSize, {'numeric'}, {'vector', 'numel', 2, 'integer', 'positive'});
    if ~isequal(imageSize, stereoParams.CameraParameters2.ImageSize)
        error('dvrk_endo_calib:ImageSizeMismatch', 'The calibrated images must have the same size.');
    end

    [K1, D1, K2, D2, rotation, translation] = stereoParametersToOpenCV(stereoParams);
    metersPerUnit = toMeters(stereoParams.WorldUnits);
    translation = double(translation(:)) * metersPerUnit;
    baseline = norm(translation);
    if ~isfinite(baseline) || baseline <= 0
        error('dvrk_endo_calib:InvalidBaseline', 'Expected a finite, nonzero stereo baseline.');
    end

    % Rectification geometry depends on calibration and image size, so blank images suffice.
    blank = zeros(imageSize, 'uint8');
    % R2026b can return stale projection matrices when reusing its rectification cache.
    rectificationParams = stereoParameters(stereoParams.CameraParameters1, ...
        stereoParams.CameraParameters2, stereoParams.PoseCamera2);
    [rectified, ~, ~, P1, P2, R1, R2] = rectifyStereoImages( ...
        blank, blank, rectificationParams, 'OutputView', 'valid');

    % The returned P coordinates are relative to the first rectified pixel.
    % Center the MATLAB view in the raw-size canvas used by ROS image_proc.
    offset = floor((imageSize - [size(rectified, 1), size(rectified, 2)]) / 2);
    viewShift = [1, 0, offset(2); 0, 1, offset(1); 0, 0, 1];
    P1 = viewShift * P1;
    P2 = viewShift * P2;
    P1(:, 4) = P1(:, 4) * metersPerUnit;
    P2(:, 4) = P2(:, 4) * metersPerUnit;
    if P2(1, 4) >= 0
        error('dvrk_endo_calib:StereoOrder', ...
              'Expected negative right projection Tx. Check the left/right camera order.');
    end

    % ROS uses meters, while dvrk_data uses millimeters for stereo geometry.
    P1mm = P1;
    P2mm = P2;
    P1mm(:, 4) = P1(:, 4) * 1000;
    P2mm(:, 4) = P2(:, 4) * 1000;
    translationMM = translation * 1000;
    stereo = struct('K1', K1, 'D1', reshape(D1, 1, []), ...
                    'K2', K2, 'D2', reshape(D2, 1, []), ...
                    'R', rotation, 'T', translationMM, ...
                    'R1', R1, 'R2', R2, 'P1', P1mm, 'P2', P2mm);

    if ~isfolder(outputDir)
        createDirectory(outputDir);
    end
    stagingDir = tempname(outputDir);
    createDirectory(stagingDir);
    cleanup = onCleanup(@() rmdir(stagingDir, 's')); %#ok<NASGU>
    writeCameraInfo(fullfile(stagingDir, 'left.yaml'), options.LeftName, imageSize, K1, D1, R1, P1);
    writeCameraInfo(fullfile(stagingDir, 'right.yaml'), options.RightName, imageSize, K2, D2, R2, P2);
    writeStereoCalibration(fullfile(stagingDir, 'stereo_calibration.yaml'), imageSize, baseline * 1000, stereo);

    for name = ["left.yaml", "right.yaml", "stereo_calibration.yaml"]
        [success, message] = movefile(fullfile(stagingDir, name), fullfile(outputDir, name), 'f');
        if ~success
            error('dvrk_endo_calib:InstallOutput', 'Unable to install %s. %s', name, message);
        end
    end
end

function scale = toMeters(units)
    switch lower(strtrim(string(units)))
        case {"millimeters", "millimeter", "mm"}
            scale = 1e-3;
        case {"centimeters", "centimeter", "cm"}
            scale = 1e-2;
        case {"meters", "meter", "m"}
            scale = 1;
        case {"inches", "inch", "in"}
            scale = 0.0254;
        otherwise
            error('dvrk_endo_calib:UnknownWorldUnits', ...
                  'Cannot convert calibration world units "%s" to meters.', units);
    end
end

function writeCameraInfo(path, name, imageSize, K, D, R, P)
    [file, cleanup] = openYaml(path); %#ok<ASGLU>
    fprintf(file, 'image_width: %d\nimage_height: %d\n', imageSize(2), imageSize(1));
    fprintf(file, 'camera_name: ''%s''\n', strrep(char(name), '''', ''''''));
    writeMatrix(file, 'camera_matrix', K);
    fprintf(file, 'distortion_model: plumb_bob\n');
    writeMatrix(file, 'distortion_coefficients', reshape(D, 1, []));
    writeMatrix(file, 'rectification_matrix', R);
    writeMatrix(file, 'projection_matrix', P);
end

function writeStereoCalibration(path, imageSize, baselineMM, stereo)
    [file, cleanup] = openYaml(path); %#ok<ASGLU>
    calibrationDate = datetime('now', 'TimeZone', 'UTC', 'Format', "yyyy-MM-dd'T'HH:mm:ss'Z'");
    fprintf(file, '%%YAML:1.0\n---\ntype: "dvrk_calibration:stereo@1.0.0"\n');
    fprintf(file, 'calibration_date: "%s"\ndistortion_model: plumb_bob\n', char(calibrationDate));
    fprintf(file, 'image_width: %d\nimage_height: %d\n', imageSize(2), imageSize(1));
    fprintf(file, 'baseline_mm: %.17g\n', baselineMM);

    t = stereo.T;
    crossT = [0, -t(3), t(2); t(3), 0, -t(1); -t(2), t(1), 0];
    stereo.E = crossT * stereo.R;
    stereo.F = (stereo.K2.' \ stereo.E) / stereo.K1;

    % Derive disparity reprojection from the same centered projections.
    p1 = stereo.P1;
    p2 = stereo.P2;
    tx = p2(1, 4) / p2(1, 1) - p1(1, 4) / p1(1, 1);
    stereo.Q = [1, 0, 0, -p1(1, 3); 0, 1, 0, -p1(2, 3); ...
                0, 0, 0, p1(1, 1); 0, 0, -1 / tx, (p1(1, 3) - p2(1, 3)) / tx];
    names = fieldnames(stereo);
    for index = 1:numel(names)
        key = names{index};
        writeMatrix(file, key, stereo.(key), true);
    end
end

function createDirectory(path)
    [success, message] = mkdir(path);
    if ~success
        error('dvrk_endo_calib:CreateOutput', 'Unable to create %s. %s', path, message);
    end
end

function [file, cleanup] = openYaml(path)
    [file, message] = fopen(path, 'w');
    if file < 0
        error('dvrk_endo_calib:OpenOutput', 'Unable to write %s. %s', path, message);
    end
    cleanup = onCleanup(@() fclose(file));
end

function writeMatrix(file, key, matrix, openCV)
    [rows, cols] = size(matrix);
    values = reshape(matrix.', 1, []);
    if nargin == 4 && openCV
        fprintf(file, '%s: !!opencv-matrix\n  rows: %d\n  cols: %d\n  dt: d\n', key, rows, cols);
    else
        fprintf(file, '%s:\n  rows: %d\n  cols: %d\n', key, rows, cols);
    end
    fprintf(file, '  data: [%.17g', values(1));
    fprintf(file, ', %.17g', values(2:end));
    fprintf(file, ']\n');
end
