-- Hidden from the menu for now: it is only listed while this table is named `info`.
info_hidden = {
    id = "pressure_advance",
    type = "project.plugin",
    title = "DR Pressure Advance Pattern",
    menu = "Calibration/DR Pressure Advance",
    params = {
        {name = "tool", label = "Tool / Extruder", type = "int", default = 1},
        {name = "start_pa", label = "Start Value", type = "float", default = 0.0},
        {name = "end_pa", label = "End Value", type = "float", default = 0.08},
        {name = "pa_step", label = "Step", type = "float", default = 0.004},
        {name = "label_step", label = "Label Every", type = "float", default = 0.01},
        {name = "height", label = "Pattern Height  [mm]", type = "float", default = 2.0},
        {name = "speed", label = "Perimeter Speed  [mm/s]", type = "float", default = 120}
    }
}

-- A frame with nested chevrons, all printed on the same layers. Every chevron has its own
-- pressure advance (object_pressure_advance of its parts), which the slicer sends right before
-- the chevron is printed. The chevron with the sharpest tip (no bulge, no gap after the corner)
-- shows the best value; the strip on the right lists the values.
function execute(opts)
    local common = require('calib_common')

    local bed = api.project:current_bed()
    local tool = common.clamp_tool(bed, opts.tool)

    local step = math.max(0.0005, math.abs(opts.pa_step))
    local count = math.floor(math.abs(opts.end_pa - opts.start_pa) / step + 0.5) + 1
    count = math.max(2, math.min(count, 60))
    local direction = (opts.end_pa >= opts.start_pa) and 1 or -1

    local nozzle = common.nozzle_diameter(bed, tool, 0.4)
    local line = nozzle * 1.125
    local layer_height = bed:print_presets():value("layer_height")
    local height = common.layers_for(opts.height, layer_height, 3) * layer_height

    -- The first layer is as high as the others.
    bed:print_presets():set("first_layer_height", layer_height)
    api.project:clear_layer_custom_steps(bed)

    local c45 = math.sqrt(0.5)
    local arm_len = 25                 -- length of one arm of a chevron
    local wall = 4 * line              -- two perimeters on each side, no infill
    local gap = 1.6                    -- clearance between neighbouring chevrons
    local pitch = (wall + gap) / c45   -- Y distance between nested chevrons
    local span_x = 2 * arm_len * c45   -- width of a chevron
    local rise = arm_len * c45         -- Y distance from the arm ends to the tip

    local margin = 4
    local frame_wall = wall
    local inner_w = span_x + 2 * margin
    local inner_h = rise + pitch * (count - 1) + wall + 2 * margin
    local strip_w = 16
    local label_h = math.max(2.5, math.min(4, pitch * 2))

    -- Centered cube helper: a box centered in X/Y at (cx, cy), from z = 0.
    local function box(w, d, h)
        local m = api.make_cube(w, d, h)
        m:translate(-w / 2, -d / 2, 0)
        return m
    end

    -- Frame (first part of the object), with the label strip on the right.
    local frame_params = {object_pressure_advance = opts.start_pa}
    local outer_w = inner_w + 2 * frame_wall
    local outer_h = inner_h + 2 * frame_wall
    local base_mesh = box(outer_w, frame_wall, height)
    local other_volumes = {}
    local function add_part(mesh, x, y, rot, params)
        table.insert(other_volumes, {
            mesh = mesh,
            type = VolumeType.Solid,
            translate = {x = x, y = y, z = 0},
            rotate = rot and {z = rot} or nil,
            params = params
        })
    end
    local half_h = outer_h / 2 - frame_wall / 2
    add_part(box(outer_w, frame_wall, height), 0, half_h, nil, frame_params)
    add_part(box(frame_wall, outer_h, height), -outer_w / 2 + frame_wall / 2, 0, nil, frame_params)
    add_part(box(frame_wall, outer_h, height), outer_w / 2 - frame_wall / 2, 0, nil, frame_params)

    local strip_x = outer_w / 2 + strip_w / 2 - frame_wall / 2
    local strip_height = 3 * layer_height
    add_part(box(strip_w, outer_h, strip_height), strip_x, 0, nil, frame_params)

    -- Chevrons, tip towards +Y, nested from the bottom of the frame up.
    local y0 = -inner_h / 2 + margin + wall / 2
    local d = (arm_len / 2 - wall / 2) * c45
    local label_every = math.max(1, math.floor(opts.label_step / step + 0.5))
    for i = 1, count do
        local pa = opts.start_pa + direction * step * (i - 1)
        local params = {object_pressure_advance = math.max(0, pa)}
        -- Center of each arm: halfway between its end and the tip.
        local cy = y0 + pitch * (i - 1) + rise / 2
        add_part(box(arm_len, wall, height), -d, cy, 45, params)
        add_part(box(arm_len, wall, height), d, cy, -45, params)

        if (i - 1) % label_every == 0 or i == count then
            local ok, mesh = pcall(function()
                return api.emboss_text {
                    font = api.get_default_font(),
                    text = string.format("%.3f", pa):gsub("0+$", ""):gsub("%.$", ""),
                    depth = 0.6,
                    line_height = label_h
                }
            end)
            if ok and mesh ~= nil then
                local b = mesh:bounds()
                table.insert(other_volumes, {
                    mesh = mesh,
                    type = VolumeType.Solid,
                    translate = {
                        x = strip_x - (b.min_x + b.max_x) / 2,
                        y = y0 + pitch * (i - 1) - (b.min_y + b.max_y) / 2,
                        z = strip_height - 0.1 - b.min_z
                    },
                    params = frame_params
                })
            end
        end
    end

    api.project:add_object{
        mesh = base_mesh,
        other_volumes = other_volumes,
        translate = {x = 0, y = -half_h, z = 0},
        params = frame_params,
        object_params = {
            extruder = tool,
            fill_density = "100%",
            perimeters = 2,
            perimeter_speed = opts.speed,
            external_perimeter_speed = opts.speed
        }
    }
end
