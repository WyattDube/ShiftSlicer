#include "ExtrusionProcessor.hpp"

#include <array>
#include <cassert>
#include <iterator>
#include <optional>
#include <cstddef>

#include "libslic3r/ClipperUtils.hpp"
#include "Slic3r/Exception.hpp"
#include "libslic3r/ExtrudeConfig.hpp"
#include "libslic3r/Line.hpp"
#include "libslic3r/Polygon.hpp"
#include "libslic3r/ConfigViews.hpp"

using namespace Slic3r::Biz;

namespace Slic3r::ExtrusionProcessor {

ExtrusionPaths calculate_and_split_overhanging_extrusions(const ExtrusionPath                             &path,
                                                          const AABBTreeLines::LinesDistancer<Linef>      &unscaled_prev_layer,
                                                          const AABBTreeLines::LinesDistancer<CurledLine> &prev_layer_curled_lines)
{
    ExtrusionProcessor::PropertiesEstimationConfig config{};
    config.add_corners = true;
    config.prev_layer_boundary_offset = true;
    config.flow_width = path.width();
    std::vector<ExtendedPoint> extended_points = estimate_points_properties<true>(
        path.polyline.points, unscaled_prev_layer, config
    );

    std::vector<std::pair<float, float>> calculated_distances(extended_points.size());

    for (size_t i = 0; i < extended_points.size(); i++) {
        const ExtendedPoint &curr = extended_points[i];
        const ExtendedPoint &next = extended_points[i + 1 < extended_points.size() ? i + 1 : i];

        // The following code artifically increases the distance to provide slowdown for extrusions that are over curled lines
        float        proximity_to_curled_lines = 0.0;
        const double dist_limit                = 10.0 * path.width();
        {
            Vec2d middle       = 0.5 * (curr.position + next.position);
            auto  line_indices = prev_layer_curled_lines.all_lines_in_radius(scaled(middle), scale_(dist_limit));
            if (!line_indices.empty()) {
                double len = (next.position - curr.position).norm();
                // For long lines, there is a problem with the additional slowdown. If by accident, there is small curled line near the middle
                // of this long line
                //  The whole segment gets slower unnecesarily. For these long lines, we do additional check whether it is worth slowing down.
                // NOTE that this is still quite rough approximation, e.g. we are still checking lines only near the middle point
                // TODO maybe split the lines into smaller segments before running this alg? but can be demanding, and GCode will be huge
                if (len > 8) {
                    Vec2d dir   = Vec2d(next.position - curr.position) / len;
                    Vec2d right = Vec2d(-dir.y(), dir.x());

                    Polygon box_of_influence = {
                        scaled(Vec2d(curr.position + right * dist_limit)),
                        scaled(Vec2d(next.position + right * dist_limit)),
                        scaled(Vec2d(next.position - right * dist_limit)),
                        scaled(Vec2d(curr.position - right * dist_limit)),
                    };

                    double projected_lengths_sum = 0;
                    for (size_t idx : line_indices) {
                        const CurledLine &line   = prev_layer_curled_lines.get_line(idx);
                        Lines             inside = intersection_ln({{line.a, line.b}}, {box_of_influence});
                        if (inside.empty())
                            continue;
                        double projected_length = abs(dir.dot(unscaled(Vec2d((inside.back().b - inside.back().a).cast<double>()))));
                        projected_lengths_sum += projected_length;
                    }
                    if (projected_lengths_sum < 0.4 * len) {
                        line_indices.clear();
                    }
                }

                for (size_t idx : line_indices) {
                    const CurledLine &line                 = prev_layer_curled_lines.get_line(idx);
                    float             distance_from_curled = unscaled(Biz::Algorithms::Line::line_alg::distance_to(line, Point(scaled(middle))));
                    float proximity = (1.0 - (distance_from_curled / dist_limit)) * (1.0 - (distance_from_curled / dist_limit)) *
                                      (line.curled_height / (path.height() * 10.0f)); // max_curled_height_factor from SupportSpotGenerator
                    proximity_to_curled_lines = std::max(proximity_to_curled_lines, proximity);
                }
            }
        }
        calculated_distances[i].first  = std::max(curr.distance, next.distance);
        calculated_distances[i].second = proximity_to_curled_lines;
    }

    ExtrusionPaths      result;
    ExtrusionAttributes new_attrs = path.attributes();
    new_attrs.overhang_attributes = std::optional<OverhangAttributes>(
        {calculated_distances[0].first, calculated_distances[0].first, calculated_distances[0].second});
    result.emplace_back(new_attrs);
    result.back().polyline.append(scaled(extended_points[0].position));
    size_t sequence_start_index = 0;
    for (size_t i = 1; i < extended_points.size(); i++) {
        result.back().polyline.append(scaled(extended_points[i].position));
        result.back().overhang_attributes_mutable()->end_distance_from_prev_layer = extended_points[i].distance;

        if (std::abs(calculated_distances[sequence_start_index].first - calculated_distances[i].first) < 0.001 * path.attributes().width &&
            std::abs(calculated_distances[sequence_start_index].second - calculated_distances[i].second) < 0.001) {
            // do not start new path, the attributes are similar enough
            // NOTE: a larger tolerance may be applied here. However, it makes the gcode preview much less smooth
            // (But it has very likely zero impact on the print quality.)
        } else if (i + 1 < extended_points.size()) { // do not start new path if this is last point!
            // start new path, parameters differ
            new_attrs.overhang_attributes->start_distance_from_prev_layer = calculated_distances[i].first;
            new_attrs.overhang_attributes->end_distance_from_prev_layer   = calculated_distances[i].first;
            new_attrs.overhang_attributes->proximity_to_curled_lines      = calculated_distances[i].second;
            sequence_start_index                                          = i;
            result.emplace_back(new_attrs);
            result.back().polyline.append(scaled(extended_points[i].position));
        }
    }

    return result;
};

ExtrusionEntityCollection calculate_and_split_overhanging_extrusions(const ExtrusionEntityCollection            *ecc,
                                                                     const AABBTreeLines::LinesDistancer<Linef> &unscaled_prev_layer,
                                                                     const AABBTreeLines::LinesDistancer<CurledLine> &prev_layer_curled_lines)
{
    ExtrusionEntityCollection result{};
    result.no_sort = ecc->no_sort;
    for (const auto *e : ecc->entities) {
        if (auto *col = dynamic_cast<const ExtrusionEntityCollection *>(e)) {
            result.append(calculate_and_split_overhanging_extrusions(col, unscaled_prev_layer, prev_layer_curled_lines));
        } else if (auto *loop = dynamic_cast<const ExtrusionLoop *>(e)) {
            ExtrusionLoop new_loop = *loop;
            new_loop.paths.clear();

            ExtrusionPaths paths{loop->paths};
            if (!paths.empty()) {
                ExtrusionPath& first_path{paths.front()};
                ExtrusionPath& last_path{paths.back()};

                if (first_path.attributes() == last_path.attributes()) {
                    if (first_path.polyline.size() > 1 && last_path.polyline.size() > 2) {
                        const Line start{first_path.polyline.front(), *std::next(first_path.polyline.begin())};
                        const Line end{last_path.polyline.back(), *std::next(last_path.polyline.rbegin())};

                        if (std::abs(start.direction() - end.direction()) < 1e-5) {
                            first_path.polyline.points.front() = *std::next(last_path.polyline.points.rbegin());
                            last_path.polyline.points.pop_back();
                        }
                    }
                }
            }

            for (const ExtrusionPath &p : paths) {
                auto resulting_paths = calculate_and_split_overhanging_extrusions(p, unscaled_prev_layer, prev_layer_curled_lines);
                new_loop.paths.insert(new_loop.paths.end(), resulting_paths.begin(), resulting_paths.end());
            }
            result.append(new_loop);
        } else if (auto *mp = dynamic_cast<const ExtrusionMultiPath *>(e)) {
            ExtrusionMultiPath new_mp = *mp;
            new_mp.paths.clear();
            for (const ExtrusionPath &p : mp->paths) {
                auto paths = calculate_and_split_overhanging_extrusions(p, unscaled_prev_layer, prev_layer_curled_lines);
                new_mp.paths.insert(new_mp.paths.end(), paths.begin(), paths.end());
            }
            result.append(new_mp);
        } else if (auto *op = dynamic_cast<const ExtrusionPathOriented *>(e)) {
            auto paths = calculate_and_split_overhanging_extrusions(*op, unscaled_prev_layer, prev_layer_curled_lines);
            for (const ExtrusionPath &p : paths) {
                result.append(ExtrusionPathOriented(p.polyline, p.attributes()));
            }
        } else if (auto *p = dynamic_cast<const ExtrusionPath *>(e)) {
            auto paths = calculate_and_split_overhanging_extrusions(*p, unscaled_prev_layer, prev_layer_curled_lines);
            result.append(paths);
        } else {
            throw Slic3r::InvalidArgument("Unknown extrusion entity type");
        }
    }
    return result;
}

/**
 * @brief Splits the path at the boundary of the region and adds the speed limit to the parts lying inside the region.
 *
 * Crossings with the region boundary are inserted into the path and each segment is classified by its middle point.
 * Parts shorter than the extrusion width are merged into a neighboring part to avoid tiny extrusions.
 */
static ExtrusionPaths split_path_by_speed_limit_region(
    const ExtrusionPath& path,
    const AABBTreeLines::LinesDistancer<Line>& region_boundary,
    const ExtrusionSpeedLimit speed_limit,
    const std::function<bool(ExtrusionRole)>& should_limit_role
)
{
    if (!should_limit_role(path.role())) {
        return {path};
    }

    struct PathPart
    {
        Points points;
        bool is_inside_region;
    };

    std::vector<PathPart> path_parts;
    const Points& path_points = path.polyline.points;
    for (size_t point_index = 1; point_index < path_points.size(); ++point_index) {
        const Point& segment_start = path_points[point_index - 1];
        const Point& segment_end   = path_points[point_index];

        Points segment_points = {segment_start};
        for (const auto& [crossing_point, boundary_line_index] :
             region_boundary.intersections_with_line<true>(Line{segment_start, segment_end}))
        {
            if (crossing_point != segment_points.back() && crossing_point != segment_end) {
                segment_points.emplace_back(crossing_point);
            }
        }

        segment_points.push_back(segment_end);

        for (size_t segment_point_index = 1; segment_point_index < segment_points.size();
             ++segment_point_index)
        {
            const Point& part_start     = segment_points[segment_point_index - 1];
            const Point& part_end       = segment_points[segment_point_index];
            const Point middle_point    = (part_start + part_end) / 2;
            const bool is_inside_region = region_boundary.outside(middle_point) < 0;
            if (path_parts.empty() || path_parts.back().is_inside_region != is_inside_region) {
                path_parts.push_back(
                    PathPart{.points = Points{part_start}, .is_inside_region = is_inside_region}
                );
            }

            path_parts.back().points.push_back(part_end);
        }
    }

    if (path_parts.size() <= 1) {
        if (path_parts.empty() || !path_parts.front().is_inside_region) {
            return {path};
        }

        ExtrusionAttributes attributes = path.attributes();
        attributes.speed_limits        = attributes.speed_limits | speed_limit;

        return {ExtrusionPath{path.polyline, attributes}};
    }

    const double minimal_part_length = scaled<double>(path.width());
    std::vector<PathPart> merged_parts;
    for (PathPart& path_part : path_parts) {
        if (!merged_parts.empty()
            && (Algorithms::Polyline::length(path_part.points) < minimal_part_length
                || merged_parts.back().is_inside_region == path_part.is_inside_region))
        {
            Points& previous_points = merged_parts.back().points;
            previous_points.insert(
                previous_points.end(),
                std::next(path_part.points.begin()),
                path_part.points.end()
            );
        } else {
            merged_parts.push_back(std::move(path_part));
        }
    }

    if (merged_parts.size() > 1
        && Algorithms::Polyline::length(merged_parts.front().points) < minimal_part_length)
    {
        Points& next_points = merged_parts[1].points;
        next_points.insert(
            next_points.begin(),
            merged_parts.front().points.begin(),
            std::prev(merged_parts.front().points.end())
        );
        merged_parts.erase(merged_parts.begin());
    }

    ExtrusionPaths result;
    result.reserve(merged_parts.size());
    for (PathPart& path_part : merged_parts) {
        ExtrusionAttributes attributes = path.attributes();
        if (path_part.is_inside_region) {
            attributes.speed_limits = attributes.speed_limits | speed_limit;
        }

        result.emplace_back(Polyline(std::move(path_part.points)), attributes);
    }

    return result;
}

static ExtrusionPaths split_paths_by_speed_limit_region(
    const ExtrusionPaths                      &paths,
    const AABBTreeLines::LinesDistancer<Line> &region_boundary,
    const ExtrusionSpeedLimit                  speed_limit,
    const std::function<bool(ExtrusionRole)>  &should_limit_role
) {
    ExtrusionPaths result;
    for (const ExtrusionPath &path : paths) {
        Slic3r::append(result, split_path_by_speed_limit_region(path, region_boundary, speed_limit, should_limit_role));
    }

    return result;
}

ExtrusionEntityCollection split_extrusions_by_speed_limit_region(
    const ExtrusionEntityCollection& collection,
    const AABBTreeLines::LinesDistancer<Line>& region_boundary,
    const ExtrusionSpeedLimit speed_limit,
    const std::function<bool(ExtrusionRole)>& should_limit_role
)
{
    ExtrusionEntityCollection result;
    result.no_sort = collection.no_sort;

    for (const ExtrusionEntity* extrusion_entity : collection.entities) {
        // Oriented types have to be tested before their reversible base types.
        if (const ExtrusionEntityCollection* nested_collection =
                dynamic_cast<const ExtrusionEntityCollection*>(extrusion_entity))
        {
            result.append(split_extrusions_by_speed_limit_region(
                *nested_collection,
                region_boundary,
                speed_limit,
                should_limit_role
            ));
        } else if (const ExtrusionLoop* loop = dynamic_cast<const ExtrusionLoop*>(extrusion_entity))
        {
            ExtrusionLoop split_loop{*loop};
            split_loop.paths = split_paths_by_speed_limit_region(
                loop->paths,
                region_boundary,
                speed_limit,
                should_limit_role
            );
            result.append(std::move(split_loop));
        } else if (const ExtrusionMultiPathOriented* oriented_multipath =
                       dynamic_cast<const ExtrusionMultiPathOriented*>(extrusion_entity))
        {
            result.append(
                ExtrusionMultiPathOriented{split_paths_by_speed_limit_region(
                    oriented_multipath->paths,
                    region_boundary,
                    speed_limit,
                    should_limit_role
                )}
            );
        } else if (const ExtrusionMultiPath* multipath =
                       dynamic_cast<const ExtrusionMultiPath*>(extrusion_entity))
        {
            result.append(
                ExtrusionMultiPath{split_paths_by_speed_limit_region(
                    multipath->paths,
                    region_boundary,
                    speed_limit,
                    should_limit_role
                )}
            );
        } else if (const ExtrusionPathOriented* oriented_path =
                       dynamic_cast<const ExtrusionPathOriented*>(extrusion_entity))
        {
            ExtrusionPaths path_parts{split_path_by_speed_limit_region(
                *oriented_path,
                region_boundary,
                speed_limit,
                should_limit_role
            )};
            if (path_parts.size() == 1) {
                result.append(
                    ExtrusionPathOriented{
                        std::move(path_parts.front().polyline),
                        path_parts.front().attributes()
                    }
                );
            } else {
                result.append(ExtrusionMultiPathOriented{std::move(path_parts)});
            }
        } else if (const ExtrusionPath* path = dynamic_cast<const ExtrusionPath*>(extrusion_entity))
        {
            ExtrusionPaths path_parts{split_path_by_speed_limit_region(
                *path,
                region_boundary,
                speed_limit,
                should_limit_role
            )};
            if (path_parts.size() == 1) {
                result.append(std::move(path_parts.front()));
            } else {
                result.append(ExtrusionMultiPath{path_parts});
            }
        } else {
            throw Slic3r::InvalidArgument("Unknown extrusion entity type");
        }
    }
    return result;
}

// Speed as a piecewise linear function of the distance from the previous layer.
// It is evaluated for every overhanging path, thus it does not allocate.
class SpeedSections
{
public:
    // The sections have to be added by an increasing distance. Only the first one of equal distances is used.
    void add(const float distance, const float speed)
    {
        if (m_size > 0 && m_sections[m_size - 1].distance == distance)
            return;
        assert(m_size < m_sections.size());
        assert(m_size == 0 || m_sections[m_size - 1].distance < distance);
        m_sections[m_size++] = {distance, speed};
    }

    float interpolate(const float distance) const
    {
        assert(m_size > 0);
        size_t upper = 0;
        while (upper < m_size && m_sections[upper].distance < distance)
            ++upper;

        if (upper == m_size) {
            return m_sections[m_size - 1].speed;
        } else if (upper == 0) {
            return m_sections[0].speed;
        }

        const Section &upper_dist = m_sections[upper];
        const Section &lower_dist = m_sections[upper - 1];
        const float    t          = (distance - lower_dist.distance) / (upper_dist.distance - lower_dist.distance);
        return (1.0f - t) * lower_dist.speed + t * upper_dist.speed;
    }

private:
    struct Section
    {
        float distance;
        float speed;
    };

    std::array<Section, 5> m_sections{};
    size_t                 m_size{0};
};

static float overlap_percent_to_distance(const ExtrusionAttributes& attributes, const int percent)
{
    return attributes.width * (1.f - (float(percent) / 100.f));
}

static SpeedSections calc_print_speed_sections(
    const ExtrusionAttributes& attributes,
    const Biz::Slicing::ExtrudeConfig& config,
    const float external_perimeter_reference_speed,
    const float default_speed,
    const std::size_t extruder_id
)
{
    const float speed_base = external_perimeter_reference_speed > 0 ? external_perimeter_reference_speed : default_speed;

    SpeedSections sections;
    const auto add_section = [&](const int percent, const Domain::FloatOrPercentage& print_speed) {
        const float speed = float(print_speed.get_abs_value(speed_base));
        sections.add(overlap_percent_to_distance(attributes, percent), speed < EPSILON ? speed_base : speed);
    };

    add_section(100, Domain::FloatOrPercentage{default_speed});
    if (config.enable_dynamic_overhang_speeds.at(extruder_id)) {
        add_section(75, config.overhang_speed_3.at(extruder_id));
        add_section(50, config.overhang_speed_2.at(extruder_id));
        add_section(25, config.overhang_speed_1.at(extruder_id));
        add_section(0, config.overhang_speed_0.at(extruder_id));
    }

    return sections;
}

static SpeedSections calc_fan_speed_sections(
    const ExtrusionAttributes& attributes,
    const Biz::Slicing::ExtrudeConfig& config,
    const size_t extruder_id
)
{
    SpeedSections sections;
    const auto add_section = [&](const int percent, const int fan_speed) {
        sections.add(overlap_percent_to_distance(attributes, percent), float(fan_speed));
    };

    add_section(100, 0);
    if (config.enable_dynamic_fan_speeds.at(extruder_id)) {
        add_section(75, config.overhang_fan_speed_3.at(extruder_id));
        add_section(50, config.overhang_fan_speed_2.at(extruder_id));
        add_section(25, config.overhang_fan_speed_1.at(extruder_id));
        add_section(0, config.overhang_fan_speed_0.at(extruder_id));
    }

    return sections;
}

OverhangSpeeds calculate_overhang_speed(
    const ExtrusionAttributes& attributes,
    const Biz::Slicing::ExtrudeConfig& config,
    const size_t extruder_id,
    const float external_perimeter_reference_speed,
    const float default_speed,
    const std::optional<float>& current_fan_speed
)
{
    assert(attributes.overhang_attributes.has_value());

    const SpeedSections speed_sections = calc_print_speed_sections(
        attributes,
        config,
        external_perimeter_reference_speed,
        default_speed,
        extruder_id
    );
    const SpeedSections fan_speed_sections = calc_fan_speed_sections(attributes, config, extruder_id);

    const float extrusion_speed   = std::min(speed_sections.interpolate(attributes.overhang_attributes->start_distance_from_prev_layer),
                                             speed_sections.interpolate(attributes.overhang_attributes->end_distance_from_prev_layer));
    const float curled_base_speed = speed_sections.interpolate(attributes.width * attributes.overhang_attributes->proximity_to_curled_lines);

    const float fan_speed         = std::min(fan_speed_sections.interpolate(attributes.overhang_attributes->start_distance_from_prev_layer),
                                             fan_speed_sections.interpolate(attributes.overhang_attributes->end_distance_from_prev_layer));

    OverhangSpeeds overhang_speeds = {std::min(curled_base_speed, extrusion_speed), fan_speed};
    if (!config.enable_dynamic_overhang_speeds.at(extruder_id)) {
        overhang_speeds.print_speed = -1;
    }

    if (!config.enable_dynamic_fan_speeds.at(extruder_id)) {
        overhang_speeds.fan_speed = -1;
    } else if (current_fan_speed.has_value() && (fan_speed < *current_fan_speed) && (*current_fan_speed - fan_speed) <= MIN_FAN_SPEED_NEGATIVE_CHANGE_TO_EMIT) {
        // Always allow the fan speed to be increased without any hysteresis, but the speed will be decreased only when it exceeds a limit for minimum change.
        overhang_speeds.fan_speed = *current_fan_speed;
    }

    return overhang_speeds;
}

} // namespace Slic3r::ExtrusionProcessor
