function mu = road_condition(surface, compound)
%ROAD_CONDITION  Peak tire-road friction coefficient for a surface and tire compound.
%   surface : 'dry' | 'wet' | 'snow' | 'ice'
%   compound: 'summer' | 'winter'
%   Surface values are textbook-order ranges; the compound split is an [assumed]
%   calibration (no measured tire data available). See docs/REFERENCES.md.
if nargin < 2, compound = 'summer'; end
switch lower(compound)
    case 'summer'
        tbl = struct('dry',0.85,'wet',0.55,'snow',0.18,'ice',0.07);
    case 'winter'
        tbl = struct('dry',0.80,'wet',0.55,'snow',0.30,'ice',0.20);
    otherwise
        error('road_condition:compound', 'unknown compound %s', compound);
end
if ~isfield(tbl, lower(surface))
    error('road_condition:surface', 'unknown surface %s', surface);
end
mu = tbl.(lower(surface));
end
