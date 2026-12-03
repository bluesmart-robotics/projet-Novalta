function y = sat(x, lo, hi) %#codegen
%SAT  Saturation de x dans [lo, hi].
y = min(max(x, lo), hi);
end
