function downloaded_path = SOFOpt_download_file(url, destination)
%SOFOPT_DOWNLOAD_FILE Download a file in MATLAB or GNU Octave.

if exist('websave', 'file') ~= 0 || exist('websave', 'builtin') ~= 0
    downloaded_path = websave(destination, url);
elseif exist('urlwrite', 'file') ~= 0 || exist('urlwrite', 'builtin') ~= 0
    [downloaded_path, success, message] = urlwrite(url, destination);
    if ~success
        error('SOFOpt:DownloadFailed', 'Download failed: %s', message);
    end
else
    error('SOFOpt:DownloadUnavailable', ...
        'No compatible download function is available. Download %s manually.', url);
end
end
