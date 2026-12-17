-- Hidden from the menu for now: it is only listed while this table is named `info`.
info_hidden = {
    id = "extrusion_multiplier",
    type = "project.plugin",
    title = "DR Extrusion Multiplier",
    menu = "Calibration/DR Extrusion Multiplier",
    params = {
        {name = "tool", label = "Tool / Extruder", type = "int", default = 1},
        {name = "max_offset", label = "Highest Offset  [%]", type = "float", default = 20},
        {name = "min_offset", label = "Lowest Offset  [%]", type = "float", default = -20},
        {name = "plate_size", label = "Plate Size  [mm]", type = "float", default = 30},
        {name = "plate_thickness", label = "Plate Thickness  [mm]", type = "float", default = 1.6}
    }
}

-- A 3x3 grid of flat plates. Every plate is printed with its own flow (print_flow_ratio of the
-- plate = 1 + offset / 100, on top of the extrusion multiplier of the material). The tab of each
-- plate shows its offset in percent, highest at the back left, 0 in the middle (default range).
-- The plate with the smoothest top surface (no gaps, no ridges) has the best flow: multiply the
-- extrusion multiplier of the material by (1 + offset / 100).
function execute(opts)
    local common = require('calib_common')

    local bed = api.project:current_bed()
    local tool = common.clamp_tool(bed, opts.tool)

    local size = math.max(15, opts.plate_size)
    local layer_height = bed:print_presets():value("layer_height")
    local thickness = common.layers_for(opts.plate_thickness, layer_height, 4) * layer_height
    local gap = 5
    local tab_w = math.min(16, size * 0.6)
    local tab_d = 8
    local label_h = 5
    local cell_d = size + tab_d

    api.project:clear_layer_custom_steps(bed)

    local base_mesh = nil
    local first_params = nil
    local other_volumes = {}

    for i = 1, 9 do
        local f = (i - 1) / 8
        local offset = opts.max_offset + (opts.min_offset - opts.max_offset) * f
        local params = {print_flow_ratio = math.max(0.05, 1 + offset / 100)}

        local col = (i - 1) % 3
        local row = math.floor((i - 1) / 3)   -- row 0 is at the back (+Y)
        local x0 = col * (size + gap)
        local y0 = (2 - row) * (cell_d + gap)

        -- Plate, with the tab on its back edge.
        local plate = api.make_cube(size, size, thickness)
        plate:translate(x0, y0, 0)
        if i == 1 then
            base_mesh = plate
            first_params = params
        else
            table.insert(other_volumes, {mesh = plate, type = VolumeType.Solid, params = params})
        end

        local tab = api.make_cube(tab_w, tab_d + 1, thickness)
        tab:translate(x0 + (size - tab_w) / 2, y0 + size - 1, 0)
        table.insert(other_volumes, {mesh = tab, type = VolumeType.Solid, params = params})

        -- Raised offset on the tab.
        local text = string.format("%.1f", offset):gsub("%.0$", "")
        local ok, mesh = pcall(function()
            return api.emboss_text {
                font = api.get_default_font(),
                text = text,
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
                    x = x0 + size / 2 - (b.min_x + b.max_x) / 2,
                    y = y0 + size + tab_d / 2 - (b.min_y + b.max_y) / 2,
                    z = thickness - 0.1 - b.min_z
                },
                params = params
            })
        end
    end

    api.project:add_object{
        mesh = base_mesh,
        other_volumes = other_volumes,
        params = first_params,
        object_params = {
            extruder = tool,
            fill_density = "100%",
            perimeters = 2
        }
    }
end
