-- Hidden from the menu for now: it is only listed while this table is named `info`.
info_hidden = {
    id = "max_flow_rate",
    type = "project.plugin",
    title = "DR Max Flow Rate",
    menu = "Calibration/DR Max Flow Rate",
    params = {
        {name = "tool", label = "Tool / Extruder", type = "int", default = 1},
        {name = "min_flow_rate", label = "Start Vol. Flow Rate  [mm^3/s]", type = "float", default = 2},
        {name = "max_flow_rate", label = "End Vol. Flow Rate  [mm^3/s]", type = "float", default = 38},
        {name = "height", label = "Wall Height  [mm]", type = "float", default = 40},
        {name = "base_layers", label = "Base Layers", type = "int", default = 3},
        {name = "enable_brim", label = "Enable Brim", type = "bool", default = false}
    }
}

-- A single serpentine wall printed in spiral vase mode on a wide base. The printing speed grows
-- smoothly with the height (one speed modifier for every layer, or a thin band of layers for very
-- tall walls), so the volumetric flow ramps from the start value at the top of the base to the end
-- value at the top of the wall. Find the height where the wall starts to look thin, rough or
-- under-extruded; the flow there is
--     start + (end - start) * (z - base) / (top - base)
-- which the generator also prints to the log for every 5 mm.
function execute(opts)
    local common = require('calib_common')

    local bed = api.project:current_bed()
    local tool = common.clamp_tool(bed, opts.tool)

    local nozzle = common.nozzle_diameter(bed, tool, 0.4)
    local layer_height = math.floor(nozzle * 0.75 * 100 + 0.5) / 100
    local extrusion_width = nozzle * 1.75
    local base_layers = math.max(1, opts.base_layers)
    local base_height = base_layers * layer_height
    local layers = common.layers_for(opts.height, layer_height, base_layers + 10)
    local total_height = layers * layer_height

    local presets = bed:print_presets()
    presets:set("first_layer_height", layer_height)
    presets:set("layer_height", layer_height)
    presets:set("spiral_vase", true)
    presets:set("brim_type", opts.enable_brim and "outer_only" or "no_brim")
    presets:set("brim_width", opts.enable_brim and 5 or 0)
    pcall(function() presets:set("max_volumetric_speed", 0) end)
    api.project:clear_layer_custom_steps(bed)

    -- Limits of the material and the cooling slowdown would hide the real limit of the hotend.
    local material = common.material_presets(bed, tool)
    if material ~= nil then
        pcall(function() material:set("filament_max_volumetric_speed", 0) end)
        pcall(function() material:set("slowdown_below_layer_time", 0) end)
    end

    -- The serpentine outline (160 x 100 mm), a closed band with rounded turns.
    local wall_mesh = api.emboss_svg("hreben.svg", total_height)
    local bb = wall_mesh:bounds()
    local wall_z = -bb.min_z

    -- Wide base: a rounded rectangle around the serpentine.
    local margin = 6
    local r = 8
    local bw = (bb.max_x - bb.min_x) + 2 * margin
    local bd = (bb.max_y - bb.min_y) + 2 * margin
    local bx = bb.min_x - margin
    local by = bb.min_y - margin
    local other_volumes = {}
    local function base_part(mesh, x, y)
        table.insert(other_volumes, {
            mesh = mesh,
            type = VolumeType.Solid,
            translate = {x = x, y = y, z = 0}
        })
    end
    base_part(api.make_cube(bw - 2 * r, bd, base_height), bx + r, by)
    base_part(api.make_cube(bw, bd - 2 * r, base_height), bx, by + r)
    for _, c in ipairs({{bx + r, by + r}, {bx + bw - r, by + r}, {bx + r, by + bd - r}, {bx + bw - r, by + bd - r}}) do
        base_part(api.make_cylinder(r, base_height, 5), c[1], c[2])
    end

    -- Speed ramp: one modifier per band of layers above the base.
    local ramp_layers = layers - base_layers
    local bands = math.min(ramp_layers, 150)
    local layers_per_band = ramp_layers / bands
    for i = 1, bands do
        local z_from = base_height + math.floor((i - 1) * layers_per_band + 0.5) * layer_height
        local z_to = base_height + math.floor(i * layers_per_band + 0.5) * layer_height
        if z_to > z_from then
            local f = (bands == 1) and 0 or (i - 1) / (bands - 1)
            local flow = opts.min_flow_rate + (opts.max_flow_rate - opts.min_flow_rate) * f
            local speed = common.flow_to_speed(flow, extrusion_width, layer_height)
            table.insert(other_volumes, {
                mesh = api.make_cube(bw + 2, bd + 2, z_to - z_from),
                type = VolumeType.Modifier,
                translate = {x = bx - 1, y = by - 1, z = z_from},
                params = {
                    perimeter_speed = speed,
                    external_perimeter_speed = speed
                }
            })
        end
    end

    for z = 5, total_height, 5 do
        if z > base_height then
            local f = (z - base_height) / (total_height - base_height)
            print(string.format("z = %5.1f mm  ->  %.1f mm^3/s", z,
                opts.min_flow_rate + (opts.max_flow_rate - opts.min_flow_rate) * f))
        end
    end

    api.project:add_object{
        mesh = wall_mesh,
        other_volumes = other_volumes,
        translate = {z = wall_z},
        object_params = {
            extruder = tool,
            fill_density = "0%",
            perimeters = 1,
            top_solid_layers = 0,
            bottom_solid_layers = base_layers,
            external_perimeter_extrusion_width = extrusion_width,
            perimeter_extrusion_width = extrusion_width
        }
    }
end
