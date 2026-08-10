function tello_s = tello_update_safe_distance(tello_s, safe_distance)
for i = 1:length(tello_s)
    tello_s(i).safe_distance = safe_distance;
end
end