function saveStruct(file, S, varargin)
%SAVESTRUCT save(file, '-struct', S, ...) that survives cloud-synced folders.
%   The data are written to a local temporary file and then moved onto the
%   target.  Writing straight onto a file that the sync client has turned
%   into a cloud-only placeholder can time out; replacing it does not.
tmp = [tempname, '.mat'];
save(tmp, '-struct', 'S', varargin{:});
[ok, msg] = movefile(tmp, file, 'f');
if ~ok
    if exist(tmp, 'file'), delete(tmp); end
    error('saveStruct:write', 'Could not write %s: %s', file, msg);
end
end
