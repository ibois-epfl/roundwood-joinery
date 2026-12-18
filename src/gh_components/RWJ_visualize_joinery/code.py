"""This component visualises a deserialized joinery by exposing all its geometric and scalar data."""
#! python3

import System
import typing

import Rhino
import Grasshopper

import ghpythonlib.treehelpers as th
from ghpythonlib.componentbase import executingcomponent as component

import roundwood_joinery
import roundwood_joinery.roundwoodJoineryBindings as rwj

import numpy as np


def _np_to_point3d(pt) -> Rhino.Geometry.Point3d:
    return Rhino.Geometry.Point3d(pt[0], pt[1], pt[2])


def _np_to_vector3d(v) -> Rhino.Geometry.Vector3d:
    return Rhino.Geometry.Vector3d(v[0], v[1], v[2])


def _np_list_to_polyline(pts) -> Rhino.Geometry.Polyline:
    rh_pts = [_np_to_point3d(pt) for pt in pts]
    if len(rh_pts) > 0:
        rh_pts.append(_np_to_point3d(pts[0]))
    return Rhino.Geometry.Polyline(rh_pts)


class RWJ_visualize_joinery(component):
    def RunScript(self,
            i_joinery: System.Collections.Generic.List[object]) -> typing.List[object]:

        o_joints = []
        o_joint_centers = []
        o_skeleton = []
        o_remaining_areas = []
        o_remaining_inertias = []
        o_remaining_section_outlines = []
        o_initial_section_outlines = []
        o_joint_face_outlines = []
        o_joint_face_centers = []
        o_joint_face_normals = []
        o_target_areas = []
        o_current_areas = []
        o_max_allowable_depths = []
        o_projected_points = []
        o_group_centroids = []
        o_dof_vectors = []

        for joint_group in i_joinery:
            group_joint_centers = []
            group_skeleton = []
            group_remaining_areas = []
            group_remaining_inertias = []
            group_remaining_sections = []
            group_initial_sections = []
            group_face_outlines = []
            group_face_centers = []
            group_face_normals = []
            group_target_areas = []
            group_current_areas = []
            group_max_depths = []
            group_projected_points = []

            for joint in joint_group.get_joints():
                group_joint_centers.append(_np_to_point3d(joint.get_center()))
                group_skeleton.append(_np_to_point3d(joint.get_closest_point_on_skeleton()))
                group_remaining_areas.append(joint.get_remaining_area())
                group_remaining_inertias.append(joint.get_remaining_inertia())

                remaining_outline = joint.get_remaining_section_outline()
                group_remaining_sections.append(_np_list_to_polyline(remaining_outline) if len(remaining_outline) > 0 else None)

                initial_outline = joint.get_initial_section_outline()
                group_initial_sections.append(_np_list_to_polyline(initial_outline) if len(initial_outline) > 0 else None)

                face_outlines_per_joint = []
                face_centers_per_joint = []
                face_normals_per_joint = []
                target_areas_per_joint = []
                current_areas_per_joint = []
                max_depths_per_joint = []
                projected_points_per_joint = []

                for face in joint.get_faces():
                    corners = face.get_corners()
                    face_outlines_per_joint.append(_np_list_to_polyline(corners))
                    face_centers_per_joint.append(_np_to_point3d(face.get_center()))
                    face_normals_per_joint.append(_np_to_vector3d(face.get_normal()))
                    target_areas_per_joint.append(face.get_target_area())
                    current_areas_per_joint.append(face.get_current_area())
                    max_depths_per_joint.append(face.get_max_allowable_depth())
                    projected_points_per_joint.append([_np_to_point3d(pt) for pt in face.get_projected_points()])

                group_face_outlines.append(face_outlines_per_joint)
                group_face_centers.append(face_centers_per_joint)
                group_face_normals.append(face_normals_per_joint)
                group_target_areas.append(target_areas_per_joint)
                group_current_areas.append(current_areas_per_joint)
                group_max_depths.append(max_depths_per_joint)
                group_projected_points.append(projected_points_per_joint)

            o_joints.append(joint_group)
            o_joint_centers.append(group_joint_centers)
            o_skeleton.append(group_skeleton)
            o_remaining_areas.append(group_remaining_areas)
            o_remaining_inertias.append(group_remaining_inertias)
            o_remaining_section_outlines.append(group_remaining_sections)
            o_initial_section_outlines.append(group_initial_sections)
            o_joint_face_outlines.append(group_face_outlines)
            o_joint_face_centers.append(group_face_centers)
            o_joint_face_normals.append(group_face_normals)
            o_target_areas.append(group_target_areas)
            o_current_areas.append(group_current_areas)
            o_max_allowable_depths.append(group_max_depths)
            o_projected_points.append(group_projected_points)
            o_group_centroids.append(_np_to_point3d(joint_group.get_centroid()))
            o_dof_vectors.append(_np_to_vector3d(joint_group.get_degree_of_freedom()))

        return [
            o_joints,
            th.list_to_tree(o_joint_centers),
            th.list_to_tree(o_skeleton),
            th.list_to_tree(o_remaining_areas),
            th.list_to_tree(o_remaining_inertias),
            th.list_to_tree(o_remaining_section_outlines),
            th.list_to_tree(o_initial_section_outlines),
            th.list_to_tree(o_joint_face_outlines),
            th.list_to_tree(o_joint_face_centers),
            th.list_to_tree(o_joint_face_normals),
            th.list_to_tree(o_target_areas),
            th.list_to_tree(o_current_areas),
            th.list_to_tree(o_max_allowable_depths),
            th.list_to_tree(o_projected_points),
            o_group_centroids,
            o_dof_vectors,
        ]
