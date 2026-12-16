-- Helpers shared by the calibration generators of this bundle.
-- This file is a module (it has no `info` table), so it is not shown in the menu.
local M = {}

-- Number of whole layers that is closest to `height` (never less than `min_layers`).
function M.layers_for(height, layer_height, min_layers)
    local layers = math.floor(height / layer_height + 0.5)
    local lowest = min_layers or 1
    if layers < lowest then
        layers = lowest
    end
    return layers
end

-- Limits a 1-based tool index to the tools of the printer.
function M.clamp_tool(bed, tool)
    if tool < 1 then
        return 1
    end
    local ok, tool_count = pcall(function()
        return bed:printer_config().tool_count
    end)
    if ok and type(tool_count) == "number" and tool_count >= 1 and tool > tool_count then
        return tool_count
    end
    return tool
end

-- Nozzle diameter of a tool (1-based index). Returns `fallback` when it cannot be read.
function M.nozzle_diameter(bed, tool, fallback)
    local ok, diameter = pcall(function()
        local tools = bed:printer_config().tools
        local tool_config = tools[tool]
        if tool_config == nil then
            tool_config = tools[1]
        end
        return tool_config:nozzle_diameter()
    end)
    if ok and diameter ~= nil then
        return diameter
    end
    return fallback or 0.4
end

-- Material presets of a tool (1-based index). Returns nil when the printer has no such slot.
function M.material_presets(bed, tool)
    local ok, presets = pcall(function()
        return bed:material_presets(tool - 1)
    end)
    if ok then
        return presets
    end
    return nil
end

-- Reads a numeric value from a ConfigBox. Returns `fallback` when it cannot be read.
function M.number_value(presets, name, fallback)
    if presets == nil then
        return fallback
    end
    local ok, value = pcall(function()
        return presets:value(name)
    end)
    if ok and type(value) == "number" then
        return value
    end
    return fallback
end

-- Printing speed [mm/s] that gives the requested volumetric flow [mm^3/s] for the given
-- extrusion width and layer height [mm] (the extrusion is a rectangle with rounded ends).
function M.flow_to_speed(flow_rate, extrusion_width, layer_height)
    local w = extrusion_width
    local h = layer_height
    local area = (w - h) * h + math.pi * (h / 2) ^ 2
    return flow_rate / area
end

-- Raised text on the front (-Y) face of a part.
--   opts.text      string to emboss
--   opts.height    letter size [mm]
--   opts.depth     how far the letters stand out of the face [mm]
--   opts.face_y    Y coordinate of the front face
--   opts.center_x  X coordinate of the text center
--   opts.center_z  Z coordinate of the text center
--   opts.overlap   [optional] how deep the letters sink into the part [mm]
-- Returns a volume definition for api.project:add_object, or nil when the text cannot be created.
function M.front_label(opts)
    local ok, volume = pcall(function()
        local mesh = api.emboss_text {
            font = api.get_default_font(),
            text = opts.text,
            depth = opts.depth,
            line_height = opts.height
        }
        local b = mesh:bounds()
        if b.max_x <= b.min_x or b.max_y <= b.min_y or b.max_z <= b.min_z then
            return nil
        end
        local overlap = opts.overlap or 0.2
        -- The text is turned by 90 degrees around X: its Y becomes the height (Z) and its
        -- depth (Z) becomes the distance from the front face (-Y).
        return {
            mesh = mesh,
            type = VolumeType.Solid,
            rotate = { x = 90 },
            translate = {
                x = opts.center_x - (b.min_x + b.max_x) / 2,
                y = opts.face_y + overlap + b.min_z,
                z = opts.center_z - (b.min_y + b.max_y) / 2
            }
        }
    end)
    if ok then
        return volume
    end
    return nil
end

return M
