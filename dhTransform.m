function T = dhTransform(theta, d, a, alpha)
% DHTRANSFORM Computes standard Denavit-Hartenberg homogeneous transformation matrix.
% Inputs:
%   theta - joint angle (radians)
%   d     - link offset / extension (meters)
%   a     - link length (meters)
%   alpha - link twist (radians)
% Output:
%   T     - 4x4 homogeneous transformation matrix

ct = cos(theta);
st = sin(theta);
ca = cos(alpha);
sa = sin(alpha);

T = [ct, -st*ca,  st*sa, a*ct;
    st,  ct*ca, -ct*sa, a*st;
    0,     sa,     ca,    d;
    0,      0,      0,    1];
end