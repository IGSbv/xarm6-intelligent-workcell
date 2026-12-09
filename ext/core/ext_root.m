function r = ext_root()
%EXT_ROOT Project root derived from this file location (ext/core/ext_root.m).
% Independent of the current folder; replaces layout assumptions elsewhere.
r=fileparts(fileparts(fileparts(mfilename('fullpath'))));
end
