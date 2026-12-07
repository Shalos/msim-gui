-- Counts the contacts that begin on its entity: the class of a Script component.
--
-- on_collision_begin is called once for every contact that begins between a collider of this entity (or of a
-- body it carries) and another collider. The count is handed out through the expression parameter the property
-- `parameter` names (the settings must define it): a script that drives the editor reads it with
-- sim.parameter(name) after the run.
local Counter = {
    properties = { parameter = "bounces" }
}

function Counter:on_start()
    self.count = 0
end

function Counter:on_collision_begin(other, contact)
    self.count = self.count + 1
    sim.set_parameter(self.parameter, self.count)
    print(string.format("bounce %d on %s at t = %.3f s, approaching at %.3f m/s", self.count, other:name(), contact.time, contact.approach_speed))
end

return Counter
