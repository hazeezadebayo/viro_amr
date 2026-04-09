#!/usr/bin/env python3

# sudo apt-get install ruby-full
# ----------- be careful!! export ROS_DOMAIN_ID=2
# . /usr/share/gazebo/setup.sh; source /opt/ros/humble/setup.bash; source ros2_ws/install/setup.bash; ros2 run viro_coverage_planner path_coverage_node.py


import numpy as np
from shapely.geometry import Polygon, Point # pip3 install shapely
from math import *
import yaml, time, json, os, subprocess, tempfile, math
from scipy.spatial.transform import Rotation
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point as rosPoint
import rclpy, traceback, shutil
from rclpy.node import Node
from rclpy.action import ActionClient
from ament_index_python.packages import get_package_share_directory
from tf2_ros import TransformException
from tf2_ros.buffer import Buffer
from tf2_ros.transform_listener import TransformListener
from tf2_ros import LookupException, ConnectivityException, ExtrapolationException
from nav_msgs.msg import OccupancyGrid
from nav2_msgs.action import NavigateThroughPoses, ComputePathToPose
from geometry_msgs.msg import PointStamped, PoseStamped
from action_msgs.msg import GoalStatus
from PIL import Image
from viro_coverage_planner.list_helper import * #from itertools import pairwise
from viro_coverage_planner.trapezoidal_coverage import calc_path as trapezoid_calc_path
from viro_coverage_planner.border_drive import border_calc_path
import viro_coverage_planner.gridsweep_cpp as gbs_cpp
import viro_coverage_planner.wavefront_cpp as wf_cpp


INSCRIBED_INFLATED_OBSTACLE = 253
# Define a custom representer for numpy float64
def float_representer(dumper, value):
    return dumper.represent_float(float(value))

# Register the representer with the PyYAML dumper
yaml.add_representer(np.float64, float_representer)


class MapDrive(Node): 
	def __init__(self):
		super().__init__('map_drive') 

		self.sub_node = rclpy.create_node('path_verifier_client')
		self.sub_node.get_logger().info('Created path_verifier_client node')
		self.compute_path_to_pose_client = ActionClient(self.sub_node, ComputePathToPose, 'compute_path_to_pose')
		self.goal_msg = ComputePathToPose.Goal()
		self.x = None
		self.y = None
		
		self.rospack  = get_package_share_directory('viro_coverage_planner') 

		# PARAMETERS
		default_yaml = os.path.join(self.rospack, 'config', 'full_path_cov_poses.yaml')
		self.declare_parameter("pose_yaml_file", default_yaml)
		self.declare_parameter("clicked_point_topic", "/clicked_point")
		self.declare_parameter("global_costmap_topic", "/global_costmap/costmap")
		self.declare_parameter("local_costmap_topic", "/local_costmap/costmap")
		
		self.filename = self.get_parameter("pose_yaml_file").get_parameter_value().string_value
		self.clicked_point_topic = self.get_parameter("clicked_point_topic").get_parameter_value().string_value
		self.global_costmap_topic = self.get_parameter("global_costmap_topic").get_parameter_value().string_value
		self.local_costmap_topic = self.get_parameter("local_costmap_topic").get_parameter_value().string_value

		# Initialize Mission State
		self.pose_output = {}
		self.last_points = {}
		self.last_path = None
		self.lClickPoints = []
		self.local_costmap = None
		self.global_costmap = None
		self.goal_handle = None
		self.result_future = None
		self.feedback = None
		self.img = None
		
		self.declare_parameter("global_frame", "map")
		self.declare_parameter("robot_width", 0.6) 
		self.declare_parameter("costmap_max_non_lethal", 70)
		self.declare_parameter("boustrophedon_decomposition", True)
		self.declare_parameter("border_drive", False)
		self.declare_parameter("base_frame", "base_footprint")
		self.declare_parameter("num_points", 2) 
		self.declare_parameter("min_wp_dist", 4.5) 
		self.declare_parameter("mode", 1)
		self.declare_parameter("offset", 0.0) 		# if mode == 1
		self.declare_parameter("scale_m1", 1.0)  	# if mode == 1
		self.declare_parameter("bStartTop", False)  # if mode == 1
		self.declare_parameter("scale_m2_res", 0.2)	# if mode == 2
		self.declare_parameter("scale_m3", 1)  		# if mode == 3
		self.declare_parameter("close_dist_thresh", 0.5)
		
		self.global_frame = self.get_parameter("global_frame").get_parameter_value().string_value 
		self.robot_width = self.get_parameter("robot_width").get_parameter_value().double_value
		self.costmap_max_non_lethal = self.get_parameter("costmap_max_non_lethal").get_parameter_value().integer_value
		self.boustrophedon_decomposition = self.get_parameter("boustrophedon_decomposition").get_parameter_value().bool_value #  False #
		self.border_drive = self.get_parameter("border_drive").get_parameter_value().bool_value
		self.base_frame = self.get_parameter("base_frame").get_parameter_value().string_value
		self.num_points = self.get_parameter("num_points").get_parameter_value().integer_value
		self.min_wp_dist = self.get_parameter("min_wp_dist").get_parameter_value().double_value
		self.mode = self.get_parameter("mode").get_parameter_value().integer_value
		self.offset = self.get_parameter("offset").get_parameter_value().double_value
		self.scale_m1 = self.get_parameter("scale_m1").get_parameter_value().double_value
		self.bStartTop = self.get_parameter("bStartTop").get_parameter_value().bool_value
		self.scale_m2_res = self.get_parameter("scale_m2_res").get_parameter_value().double_value
		self.scale_m3 = self.get_parameter("scale_m3").get_parameter_value().integer_value
		
		self.is_capturing = False # Default to disabled
		self.clicked_point_sub = self.create_subscription(PointStamped, self.clicked_point_topic, self.rvizPointReceived, 1)
		self.costmap_sub = self.create_subscription(OccupancyGrid, self.global_costmap_topic, self.globalCostmapReceived, 10)
 
		self.create_subscription(OccupancyGrid, self.local_costmap_topic, self.localCostmapReceived, 10)  

		# Dynamic Control Service
		from viro_nav_msgs.srv import CoverageControl
		self.control_service = self.create_service(CoverageControl, 'coverage_control', self.handle_coverage_control)

		self.pub_marker = self.create_publisher(MarkerArray, '/path_coverage_marker', 16) 
		
		self.tfBuffer = Buffer()
		self.tf_listener = TransformListener(self.tfBuffer, self)

		self.get_logger().info('parameters::::global_frame::robot_width::costmap_max_non_lethal::boustrophedon_decomposition::border_drive::base_frame::num_points::min_wp_dist.')
		self.get_logger().info('::::::::::::::'+str(self.global_frame)+'::'+str(self.robot_width)+'::'+str(self.costmap_max_non_lethal)+'::'+str(self.boustrophedon_decomposition)+'::'+str(self.border_drive)+'::'+str(self.base_frame)+'::'+str(self.num_points)+'::'+str(self.min_wp_dist)+'.')
		self.get_logger().info("Path coverage node initialized successfully...")
	

	def localCostmapReceived(self, costmap):
		#self.get_logger().info('local costmap received')
		self.local_costmap = costmap
		self.local_costmap_width = costmap.info.width * costmap.info.resolution
		self.local_costmap_height = costmap.info.height * costmap.info.resolution


	def globalCostmapReceived(self, costmap):
		#self.get_logger().info('global costmap received')
		self.global_costmap = costmap

	
	def visualization_cleanup(self):
		for id, points in self.last_points.items():
			if points is not None:
				self.visualize_trapezoid(points, id=id, show=False)
			self.last_points = {}
		if self.last_path is not None:
			self.visualize_path(self.last_path, False)
			self.last_path = None


	def visualize_cell(self, points, show=True, close=True):
		self.visualize_trapezoid(points, show, close)


	def visualize_area(self, points, show=True, close=True):
		self.visualize_trapezoid(points, show, close, id=1, red=1.0, blue=0.0)


	def visualize_trapezoid(self, points, show=True, close=True, id=0, red=0.0, green=0.0, blue=1.0):
		if len(points) < 2: 
			return
		self.last_points[id] = points if show else None
		
		marker = Marker()
		marker.header.frame_id = self.global_frame
		marker.header.stamp = self.get_clock().now().to_msg()
		marker.ns = "trapezoid"
		marker.id = id
		marker.type = Marker.LINE_STRIP
		marker.action = Marker.ADD if show else Marker.DELETE
		marker.pose.orientation.w = 1.0
		marker.scale.x = 0.05 # thicker lines
		marker.color.r = float(red)
		marker.color.g = float(green)
		marker.color.b = float(blue)
		marker.color.a = 1.0
		
		# Add Z-offset to avoid Z-fighting
		z_offset = 0.1

		if close and len(points) > 2:
			temp_points = points + [points[0]]
		else:
			temp_points = points

		for pt in temp_points:
			p = rosPoint()
			p.x = float(pt[0])
			p.y = float(pt[1])
			p.z = z_offset
			marker.points.append(p)

		marker_array = MarkerArray()
		marker_array.markers.append(marker)
		self.pub_marker.publish(marker_array)
		# Removed blocking sleep for better performance


	def visualize_path(self, path, show=True):
		self.last_path = path if show else None
		marker_array = MarkerArray()
		
		i = 0
		for pos_last, pos_cur in pairwise(path):
			msg = Marker()
			msg.header.frame_id = self.global_frame
			msg.header.stamp = self.get_clock().now().to_msg()
			msg.ns = "path"
			msg.id = i
			msg.type = Marker.ARROW
			msg.action = Marker.ADD if show else Marker.DELETE
			msg.pose.orientation.w = 1.0
			msg.scale.x = 0.02 # shaft diameter
			msg.scale.y = 0.06 # head diameter
			msg.scale.z = 0.06 # head length
			msg.color.g = 1.0
			msg.color.a = 1.0
			
			z_offset = 0.15 # Slightly higher than polygon
			
			p_start = rosPoint()
			p_start.x = float(pos_last[0])
			p_start.y = float(pos_last[1])
			p_start.z = z_offset
			msg.points.append(p_start)
			
			p_end = rosPoint()
			p_end.x = float(pos_cur[0])
			p_end.y = float(pos_cur[1])
			p_end.z = z_offset
			msg.points.append(p_end)
			
			marker_array.markers.append(msg)
			i += 1
		
		self.pub_marker.publish(marker_array)
		self.get_logger().info("visualize_path completed...")


	def handle_coverage_control(self, request, response):
		command = request.command.lower()
		if command == "start":
			self.is_capturing = True
			response.success = True
			response.message = "Coverage point capture ENABLED"
		elif command == "stop":
			self.is_capturing = False
			response.success = True
			response.message = "Coverage point capture DISABLED"
		elif command == "clear":
			self.lClickPoints = []
			self.visualization_cleanup()
			self._clear_waypoint_file()
			response.success = True
			response.message = "Coverage points and waypoint file CLEARED"
		else:
			response.success = False
			response.message = f"Unknown command: {command}. Use 'start', 'stop', or 'clear'."
		self.get_logger().info(response.message)
		return response

	def _clear_waypoint_file(self):
		"""Surgical Reset: Wipes Disk File and resets all In-Memory mission data."""
		self.get_logger().info(f"UNIFYING RESET: Purging mission state from memory and {self.filename}")
		
		# 1. Clear memory buffers
		self.pose_output = {}
		self.last_points = {}
		self.last_path = None
		
		# 2. Wipe disk file (direct truncation)
		try:
			with open(self.filename, 'w') as f:
				yaml.dump({}, f)
			self.get_logger().info("Mission file truncated to empty.")
		except Exception as e:
			self.get_logger().error(f"Failed to truncate mission file {self.filename}: {e}")

	def rvizPointReceived(self, point):
		if not self.is_capturing:
			self.get_logger().debug("Ignored point: Capture is DISABLED. Call 'coverage_control' service to enable.")
			return
		
		# If this is the FIRST point of a new sequence, trigger a fresh start
		if len(self.lClickPoints) == 0:
			self._clear_waypoint_file()

		# print('i heard: ', point)
		self.lClickPoints.append(point)
		points = [(p.point.x, p.point.y) for p in self.lClickPoints]
		self.global_frame = point.header.frame_id
		# print('len(self.lClickPoints): ', len(self.lClickPoints))
		if len(self.lClickPoints) > 2:
			# All points must have same frame_id
			if len(set([p.header.frame_id for p in self.lClickPoints])) != 1:
				raise ValueError()
			points_x = [p.point.x for p in self.lClickPoints]
			points_y = [p.point.y for p in self.lClickPoints]
			# Robust distance-based polygon trigger (default 0.5m)
			close_dist_thresh = self.get_parameter("close_dist_thresh").value
			dist_to_start = math.sqrt((points_x[0] - points_x[-1])**2 + (points_y[0] - points_y[-1])**2)
			if dist_to_start < close_dist_thresh:
				# last point is close to maximum, construct polygon
				self.get_logger().info("Creating polygon %s" % (str(points)))
				#self.get_logger().info("i got here 0")
				self.visualize_area(points, close=True)
				#self.get_logger().info("i got here 00")
				if self.boustrophedon_decomposition:
					self.get_logger().info("do_boustrophedon initiated...")
					self.do_boustrophedon(Polygon(points), self.global_costmap)
				else:
					self.get_logger().info("drive_polygon initiated...")
					self.drive_polygon(Polygon(points))
				self.visualize_area(points, close=True, show=False)
				self.lClickPoints = []
				# this signifies the end afterwhich everything is cleaned.
				self.get_logger().info("writing the data to the YAML file...")
				
				# Initialize previous pose to avoid errors on the first iteration
				prev_pose = None
				updated_pose_output = {}

				for i in range(len(self.pose_output)):
					# Check if the key exists in the dictionary
					if i in self.pose_output and 'position' in self.pose_output[i]:
						current_pose = self.pose_output[i]['position']

						# Skip point if it has the same x and y as the previous pose
						if prev_pose is not None and \
						abs(current_pose['x'] - prev_pose['x']) < 0.03 and \
						abs(current_pose['y'] - prev_pose['y']) < 0.03:
							continue

						# Add current pose to the updated dictionary
						updated_pose_output[len(updated_pose_output)+1] = self.pose_output[i]
						prev_pose = current_pose

				# Write the data to the YAML file
				updated_pose_output["updatetime"] = time.time_ns()
				
				# Truncate and write complete mission
				try:
					with open(self.filename, "w") as f:
						yaml.dump(updated_pose_output, f)
					self.get_logger().info(f"Mission saved: {len(updated_pose_output)-1} points to {self.filename}")
				except Exception as e:
					self.get_logger().error(f"Failed to write mission to {self.filename}: {e}")
				
				# Reset mission buffer for immediate cleanup
				self.pose_output = {}	
				self.get_logger().info("Mission complete. Buffers cleared.")
				return
				
				# Write the data in pose_output directly to the YAML file
				# this one gets orientation error sometimes.
				# self.pose_output["updatetime"] = time.time_ns()
				# with open(self.filename, "w") as f:
				# 	yaml.dump(self.pose_output, f)

				# empty the pose_output dict	
				self.pose_output = {}	
				self.get_logger().info("this signifies the end afterwhich everything is cleaned")
				return
			# self.get_logger().info("i got here 6:")
		self.visualize_area(points, close=False)
		self.get_logger().info("finished successfully rvizPointReceived func.")


	def make_Polygons_shapely_polygons(self, Polygons):
		polygons = []
		polygon_area = []
		for polygon in Polygons:
			coords = [(x, y) for x, y in polygon]
			shapely_polygon = Polygon(coords)
			area = shapely_polygon.area
			polygons.append(shapely_polygon)
			polygon_area.append(area)
		return polygons, polygon_area


	def are_polygons_connected(self, poly1, poly2, threshold=2): 
		p1 = Polygon(poly1)
		p2 = Polygon(poly2)
		for c1 in p1.exterior.coords:
			for c2 in p2.exterior.coords:
				if math.sqrt((c1[0]-c2[0])**2 + (c1[1]-c2[1])**2) <= threshold:
					# print("c1,c2 :", c1,c2)
					return True
		return False


	def are_polygons_connected_with_increased_thresh(self, poly1, poly2):
		return self.are_polygons_connected(poly1, poly2, threshold=4)


	def find_connected_polygons(self, Polygons, polygon_area_threshold=150):
		if len(Polygons) <= 2:
			return Polygons

		polygons, polygon_area = self.make_Polygons_shapely_polygons(Polygons)

		connected_polygons = []
		associated_polygons = set()

		for i, poly1 in enumerate(polygons):

			index1 = polygons.index(poly1)

			for j, poly2 in enumerate(polygons[i+1:], start=i+1):
				if self.are_polygons_connected(poly1, poly2):
					index2 = polygons.index(poly2)
					connected_polygons.append((index1, index2))
					associated_polygons.add(poly1)
					associated_polygons.add(poly2)

			if poly1 not in associated_polygons:
				for poly2 in polygons:
				#for j, poly2 in enumerate(polygons[i+1:], start=i+1):
					if poly2 != poly1:
						if self.are_polygons_connected_with_increased_thresh(poly1, poly2):
							index2 = polygons.index(poly2)
							connected_polygons.append((index1, index2))
							associated_polygons.add(poly1)
							associated_polygons.add(poly2)
							break

			if poly1 not in associated_polygons:    
				connected_polygons.append((index1,))
				associated_polygons.add(poly1)

		if connected_polygons:

			order = []
			parent_children = {}

			for pair in connected_polygons:
				# print(pair)
				if isinstance(pair, tuple) and len(pair) == 2:
					parent, child = pair
					parent_children.setdefault(parent, []).append(child)

			for parent in range(len(connected_polygons)):
				if parent not in parent_children:
					continue
				order.append(parent)
				stack = parent_children[parent][::-1]
				while stack:
					node = stack.pop()
					if node not in parent_children:
						order.append(node)
						continue
					order.extend([node]+parent_children[node][::-1])			

			new_order = []
			for elem in order:
				if elem not in new_order:
					new_order.append(elem)
			
			# print("new_order: ", new_order)
			# self.get_logger().info('new_order: ' + str(new_order) + '.')

			ordered_polygons = [Polygons[i] for i in new_order]
			ordered_polygon_areas = [polygon_area[i] for i in new_order]

			filtered_polygons = []; 

			for polygon, area in zip(ordered_polygons, ordered_polygon_areas):
				if area >= polygon_area_threshold:
					filtered_polygons.append(polygon)

			parent_children = None; del parent_children
			order = None; del order
			new_order = None; del new_order
			ordered_polygons = None; del ordered_polygons
			ordered_polygon_areas = None; del ordered_polygon_areas

			#print("ordered_polygons: ", ordered_polygons)
			return filtered_polygons
		else:
			print("No polygons are connected.")




	def do_boustrophedon(self, poly, costmap):
		# Robust guard against missing costmap
		if costmap is None:
			self.get_logger().warn("Cannot plan: Costmap has not been received yet. Please wait a moment.")
			return

		# Sanitize and simplify polygon to resolve self-intersections and duplicates
		poly = poly.buffer(0).simplify(0.01)

		minx, miny, maxx, maxy = poly.bounds
		minx = round((minx-costmap.info.origin.position.x)/costmap.info.resolution)
		maxx = round((maxx-costmap.info.origin.position.x)/costmap.info.resolution)
		miny = round((miny-costmap.info.origin.position.y)/costmap.info.resolution)
		maxy = round((maxy-costmap.info.origin.position.y)/costmap.info.resolution)
		#self.get_logger().info("4: ") # -------------------------------------
		# Check min/max limits
		if minx < 0: minx = 0
		if maxx > costmap.info.width: maxx = costmap.info.width
		if miny < 0: miny = 0
		if maxy > costmap.info.height: maxy = costmap.info.height
		#self.get_logger().info("5: ") # -------------------------------------
		# Transform costmap values to values expected by boustrophedon_decomposition script
		rows = []
		for ix in range(int(minx), int(maxx)):
			# self.get_logger().info("6: ") # -------------------------------------
			column = []
			for iy in range(int(miny), int(maxy)):
				x = ix * costmap.info.resolution + costmap.info.origin.position.x
				y = iy * costmap.info.resolution + costmap.info.origin.position.y
				data = costmap.data[int(iy * costmap.info.width + ix)]
				if data == -1 or not poly.contains(Point([x,y])):
					# Unknown or not inside polygon: Treat as obstacle
					column.append(0)
				elif data <= self.costmap_max_non_lethal:
					# Freespace (non-lethal)
					column.append(-1)
				else:
					# Obstacle
					column.append(0)
			rows.append(column)
		# ----------------------------------------------------#
		# 				no decomposition needed yeah		  #
		# ----------------------------------------------------#
		if self.mode == 3:
			# Convert your list of lists into a numpy array
			binary_map = [[1 if cell == -1 else 0 for cell in row] for row in rows]
			binary_map_np = np.array(binary_map)
			# Convert your binary map to a PIL Image object
			self.img = Image.fromarray((binary_map_np * 255).astype(np.uint8))
			# Save the image
			# self.img.save('/home/hazeezadebayo/viro_ws/viro_agv/src/viro_coverage_planner/scripts/binary_map.png')
			# Convert the PIL Image to a NumPy array
			img_np = np.array(self.img)
			# revert pixel values
			img = 255 - img_np 
			# choose start and end position
			start_wfcpp, goal_wfcpp = wf_cpp.find_start_goal_positions(img) # start_wfcpp = (12, 0); goal_wfcpp = (20, 35)
			# distance transform wavefront
			DT = wf_cpp.transform(img, goal_wfcpp, transform_type='distance')
			DT_path = wf_cpp.wavefront(DT, start_wfcpp, goal_wfcpp, self.scale_m3)
			# wf_cpp.visualize_path(img, start_wfcpp, goal_wfcpp, DT_path)
			adjusted_DT_path = [(coord[0]*costmap.info.resolution + minx*costmap.info.resolution + costmap.info.origin.position.x, 
						coord[1]*costmap.info.resolution + miny*costmap.info.resolution + costmap.info.origin.position.y) 
						for coord in DT_path]
			path = [[float(coord) for coord in item] for item in adjusted_DT_path] 
			self.drive_path(path)
			# cleanup
			self.visualize_cell(poly.exterior.coords[:], False) 
			self.get_logger().debug("Polygon done")
			
		# ----------------------------------------------------#
		# 				do cellular decomposition 			  #
		# ----------------------------------------------------#
		elif self.mode == 2 or self.mode == 1:
			# print("7: ") # -------------------------------------
			polygons = []
			with tempfile.NamedTemporaryFile(delete=False,mode='w') as ftmp:
				ftmp.write(json.dumps(rows))
				ftmp.flush()
				# print("8: ") # -------------------------------------
				boustrophedon_script = os.path.join(self.rospack, "scripts/boustrophedon_decomposition.rb") 
				# print("9: ") # -------------------------------------
				# Check if ruby is available
			if not shutil.which("ruby"):
				self.get_logger().error("CRITICAL: 'ruby' is not installed! Please run 'sudo apt install ruby-full' or rebuild your Docker container.")
				return

			try:
				# Capture both stdout and stderr
				result = subprocess.run(["ruby", boustrophedon_script, ftmp.name], 
										 capture_output=True, text=True, check=True)
				
				if not result.stdout.strip():
					self.get_logger().error(f"Ruby script produced empty output. Stderr: {result.stderr}")
					return
					
				polygons = json.loads(result.stdout)
			except subprocess.CalledProcessError as e:
				self.get_logger().error(f"Ruby script failed with return code {e.returncode}")
				self.get_logger().error(f"Stdout: {e.stdout}")
				self.get_logger().error(f"Stderr: {e.stderr}")
				return
			except json.JSONDecodeError as e:
				self.get_logger().error(f"Failed to parse Ruby script output as JSON: {e}")
				self.get_logger().error(f"Raw output: {result.stdout}")
				return
			except Exception as e:
				self.get_logger().error(f"Unexpected error running boustrophedon: {e}")
				return

			ordered_polygons = self.find_connected_polygons(polygons)
			if not ordered_polygons:
				self.get_logger().error("Decomposition failed: No connected polygons found.")
				return

			for poly in ordered_polygons:
				points = [
						(
						(point[0]+minx)*costmap.info.resolution + costmap.info.origin.position.x,
						(point[1]+miny)*costmap.info.resolution + costmap.info.origin.position.y
						) for point in poly]
				# print("11: polygon: ") # -------------------------------------
				# print("11: points length: " + str(len(points)) +  '.' ) # -------------------------------------
				# print("11: points: " + str(points) +  '.' )
				if self.mode == 1:
					# self.get_logger().info('points length: ' + str(len(points)) + '.')
					self.drive_polygon(Polygon(points))
				elif self.mode == 2:
					self.visualize_cell(Polygon(points).exterior.coords[:])
					ox, oy = zip(*points)
					resolution = self.scale_m2_res # 0.2 # 0.5
					px, py = gbs_cpp.planning(ox, oy, resolution)
					path = list(zip(px, py))
					self.drive_path(path)
					self.visualize_cell(Polygon(points).exterior.coords[:], False) # cleanup
					self.get_logger().debug("Polygon done")
					
		self.get_logger().info("Boustrophedon Decomposition completed...")


	def euler_to_quaternion(self, yaw, pitch, roll):
		qx = math.sin(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) - math.cos(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)
		qy = math.cos(roll/2) * math.sin(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.cos(pitch/2) * math.sin(yaw/2)
		qz = math.cos(roll/2) * math.cos(pitch/2) * math.sin(yaw/2) - math.sin(roll/2) * math.sin(pitch/2) * math.cos(yaw/2)
		qw = math.cos(roll/2) * math.cos(pitch/2) * math.cos(yaw/2) + math.sin(roll/2) * math.sin(pitch/2) * math.sin(yaw/2)
		return [qx, qy, qz, qw]


	def _getPathImpl(self, start, goal, planner_id='', use_start=False):
		# self.sub_node.get_logger().debug("-------------------- 'ComputePathToPose' --------------------")
		while not self.compute_path_to_pose_client.wait_for_server(timeout_sec=1.0):
			self.sub_node.get_logger().info("'ComputePathToPose' action server not available, waiting...")

		self.goal_msg.start = start
		self.goal_msg.goal = goal
		self.goal_msg.planner_id = planner_id
		self.goal_msg.use_start = use_start

		#self.sub_node.get_logger().info('Getting path...1')
		send_goal_future = self.compute_path_to_pose_client.send_goal_async(self.goal_msg)
		#self.sub_node.get_logger().info('Getting path...2')
		rclpy.spin_until_future_complete(self.sub_node, send_goal_future)
		#self.sub_node.get_logger().info('Getting path...3')
		self.goal_handle = send_goal_future.result()
		#self.sub_node.get_logger().info('Getting path...4')

		if not self.goal_handle.accepted:
			self.get_logger().error('Get path was rejected!')
			return None
		#self.sub_node.get_logger().info('Getting path...5')

		self.result_future = self.goal_handle.get_result_async()
		#self.sub_node.get_logger().info('Getting path...6')
		rclpy.spin_until_future_complete(self.sub_node, self.result_future)
		#self.sub_node.get_logger().info('Getting path...7')
		self.status = self.result_future.result().status
		#self.sub_node.get_logger().info('Getting path...8')
		if self.status != GoalStatus.STATUS_SUCCEEDED:
			self.sub_node.get_logger().warn(f'Getting path failed with status code: {self.status}')
			return None
		self.sub_node.get_logger().info("Get path completed...") 
		return self.result_future.result().result


	def getPath(self, start, goal, planner_id='', use_start=False):
		"""Send a `ComputePathToPose` action request."""
		rtn = self._getPathImpl(start, goal, planner_id='', use_start=False)
		if not rtn:
			return None
		else:
			return rtn.path


	def get_closest_possible_goal(self, pos_last, pos_next, angle, tolerance):
		angle_quat = self.euler_to_quaternion(angle,0,0)  # tf.transformations.quaternion_from_euler(0, 0, angle)

		start = PoseStamped()
		start.header.frame_id = self.global_frame # 'map'
		start.header.stamp = self.get_clock().now().to_msg()
		start.pose.position.x = pos_last[0]
		start.pose.position.y = pos_last[1]
		start.pose.orientation.x = angle_quat[0]
		start.pose.orientation.y = angle_quat[1]
		start.pose.orientation.z = angle_quat[2]
		start.pose.orientation.w = angle_quat[3]

		goal = PoseStamped()
		goal.header.frame_id = self.global_frame # 'map'
		goal.header.stamp = self.get_clock().now().to_msg()
		goal.pose.position.x = pos_next[0]
		goal.pose.position.y = pos_next[1]
		goal.pose.orientation.x = angle_quat[0]
		goal.pose.orientation.y = angle_quat[1]
		goal.pose.orientation.z = angle_quat[2]
		goal.pose.orientation.w = angle_quat[3]

		# sanity check for a valid path
		plan = self.getPath(start, goal) # plan = self.move_base_plan(start, goal, tolerance).plan

		if plan == None:
			return None
		
		if len(plan.poses) == 0:
			return None
		
		closest = None

		for pose in plan.poses:
			pose.header.stamp = self.get_clock().now().to_msg() # rospy.Time(0) # time for lookup does not need to be exact since we are stopped
			pose.header.frame_id = self.global_frame 

			to_frame_rel = pose
			from_frame_rel = self.local_costmap.header.frame_id

			try:
				# self.get_logger().info(f'plan...1 {from_frame_rel}')
				local_pose_transform = self.tfBuffer.lookup_transform(self.global_frame, from_frame_rel, rclpy.time.Time()) 	
				local_pose = self.transform_pose(to_frame_rel, local_pose_transform)
				# print("plan...2", local_pose)

			except (TransformException, LookupException, ConnectivityException, ExtrapolationException) as ex:
				# self.get_logger().info(f'Could not transform {to_frame_rel} to {from_frame_rel}: {ex}')
				# self.get_logger().info('plan...3')
				pass 

			# self.get_logger().info('plan...4')
			cellx = round((local_pose.pose.position.x - self.local_costmap.info.origin.position.x) / self.local_costmap.info.resolution)
			celly = round((local_pose.pose.position.y - self.local_costmap.info.origin.position.y) / self.local_costmap.info.resolution)
			# self.get_logger().info('plan...5')
			cellidx = int(celly*self.local_costmap.info.width+cellx)
			# self.get_logger().info('plan...6')
			if cellidx < 0 or cellidx >= len(self.local_costmap.data):
				self.get_logger().warn("get_closest_possible_goal landed outside costmap, returning original goal.")
				return pos_next
			cost = self.local_costmap.data[cellidx]
			# self.get_logger().info('plan...7')
			if (cost >= INSCRIBED_INFLATED_OBSTACLE):
				# self.get_logger().info('plan...8')
				break
			# self.get_logger().info('plan...9')
			closest = pose
			# self.get_logger().info(f'plan...10 closest: {closest}')
		self.get_logger().info("get_closest_possible_goal completed...") 
		return (closest.pose.position.x, closest.pose.position.y)


	def transform_pose(self, pose, transform):
		# self.get_logger().info('transform_pose...0')
		# Extract translation and rotation from transform
		translation = [transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z]
		# self.get_logger().info('transform_pose...1')
		rotation = Rotation.from_quat([transform.transform.rotation.x, transform.transform.rotation.y,
                                    transform.transform.rotation.z, transform.transform.rotation.w])
		# self.get_logger().info('transform_pose...2')
		# Extract position and orientation from input pose
		position = [pose.pose.position.x, pose.pose.position.y, pose.pose.position.z]
		orientation = Rotation.from_quat([pose.pose.orientation.x, pose.pose.orientation.y,
												pose.pose.orientation.z, pose.pose.orientation.w])
		#self.get_logger().info('transform_pose...3')
		# Apply translation and rotation	
		transformed_position = rotation.apply(position) + translation # rotation * position + translation
		transformed_orientation = rotation * orientation
		#self.get_logger().info('transform_pose...4')
		# Create and return transformed pose
		transformed_pose = PoseStamped()
		#transformed_pose.header = transform.header.child_id
		transformed_pose.pose.position.x = transformed_position[0]
		transformed_pose.pose.position.y = transformed_position[1]
		transformed_pose.pose.position.z = transformed_position[2]
		transformed_pose.pose.orientation.w = transformed_orientation.as_quat()[0]
		transformed_pose.pose.orientation.x = transformed_orientation.as_quat()[1]
		transformed_pose.pose.orientation.y = transformed_orientation.as_quat()[2]
		transformed_pose.pose.orientation.z = transformed_orientation.as_quat()[3]
		return transformed_pose


	def drive_path(self, path):
		# self.get_logger().info("o_o 1: ") # -------------------------------------
		self.visualize_path(path)
		# self.get_logger().info("o_o 2: ") # -------------------------------------
		try:
			initial_pos = self.tfBuffer.lookup_transform(self.global_frame, self.base_frame, rclpy.time.Time()) 
		except (TransformException, LookupException, ConnectivityException, ExtrapolationException) as ex:
			pass 
		#self.get_logger().info("o_o 3: ") # -------------------------------------
		if self.x == None and self.y == None:
			path.insert(0, (initial_pos.transform.translation.x, initial_pos.transform.translation.y))
		else:
			path.insert(0, (self.x, self.y))
		# self.get_logger().info("o_o -==----: ")
		# self.get_logger().info("o_o 4: "+ str(path)) # -------------------------------------
		for pos_last,pos_next in pairwise(path):
			if not rclpy.ok:
				return
			# self.get_logger().info("o_o 5: ") # -------------------------------------
			pos_diff = np.array(pos_next)-np.array(pos_last)
			# self.get_logger().info("o_o 6: ") # -------------------------------------
			# angle from last to current position
			angle = atan2(pos_diff[1], pos_diff[0])
			# self.get_logger().info("o_o 7: ") # -------------------------------------
			if abs(pos_diff[0]) < self.local_costmap_width/2.0 and abs(pos_diff[1]) < self.local_costmap_height/2.0:
				# goal is visible in local costmap, check path is clear
				# self.get_logger().info("o_o 8: ") # -------------------------------------
				tolerance = min(pos_diff[0], pos_diff[1])
				closest = self.get_closest_possible_goal(pos_last, pos_next, angle, tolerance)
				# self.get_logger().info("o_o 9: ") # -------------------------------------
				if closest is None:
					continue
				pos_next = closest
			# self.get_logger().info("o_o 10: ") # -------------------------------------
			self.write_pose(float(pos_last[0]), float(pos_last[1]), float(angle)) # rotate in direction of next goal
			self.get_logger().info('EDGE1: x: ' + str(pos_last[0]) + ', y: ' + str(pos_last[1]) + ', th: '+ str(angle) + '.')
			time.sleep(0.7)
			# self.get_logger().info("o_o 11: ") # -------------------------------------
			self.get_logger().info('EDGE2 x: ' + str(pos_next[0]) + ', y: ' + str(pos_next[1]) + ', th: '+ str(angle) + '.')
			self.write_pose(pos_next[0], pos_next[1], angle)
			time.sleep(0.7)	
		# self.get_logger().info("o_o 9: ")
		self.visualize_path(path, False)
		self.get_logger().info("drive path completed...") # -------------------------------------


	def add_more_waypoints(self, x1, y1, x2, y2, angle_quat, num_waypoints):	
		# Calculate the increment values for x and y coordinates
		increment_x = (x2 - x1) / (num_waypoints + 1)
		increment_y = (y2 - y1) / (num_waypoints + 1)
		for i in range(num_waypoints):
			# Calculate the new waypoint coordinates
			new_x = x1 + (i + 1) * increment_x
			new_y = y1 + (i + 1) * increment_y
			# self.get_logger().info("-------- including points: (%f, %f)" % (new_x, new_y))
			# Append the mid waypoint to the data dictionary with the index as the key
			index = len(self.pose_output) + 1
			self.pose_output[index] = {
									"position":
									{
										"x": float(new_x),
										"y": float(new_y),
										"z": 0.0
									},
									"orientation":
									{
										"w": angle_quat[3],
										"x": angle_quat[0],
										"y": angle_quat[1],
										"z": angle_quat[2]
									},
								} 


	def write_pose(self, x, y, angle):
		#self.get_logger().info("Moving to (%f, %f, %.0f)" % (x, y, angle*180/pi))

		angle_quat = self.euler_to_quaternion(angle,0,0)

		if len(self.pose_output) >= 1:
			last_index = len(self.pose_output) 
			x1 = self.pose_output[last_index]["position"]["x"]
			y1 = self.pose_output[last_index]["position"]["y"]
			# Calculate the distance between the two coordinates
			distance = math.sqrt((x - x1)**2 + (y - y1)**2)
			# Check if the distance is greater than the minimum length
			if distance >= self.min_wp_dist:
				# Calculate the number of waypoints to add
				num_waypoints = int(distance / self.min_wp_dist) * self.num_points	
				self.get_logger().info("--x-o-x-- including (%f) points." % (num_waypoints))
				self.add_more_waypoints(x1, y1, x, y, angle_quat, num_waypoints)
			
		# Append the values to the data dictionary with the index as the key
		index = len(self.pose_output) + 1
		self.pose_output[index] = {
                                "position":
                                {
                                    "x": x,
                                    "y": y,
                                    "z": 0.0
                                },
                                "orientation":
                                {
                                    "w": angle_quat[3],
                                    "x": angle_quat[0],
                                    "y": angle_quat[1],
                                    "z": angle_quat[2]
                                },
                            } 
		self.x = x
		self.y = y


	def drive_polygon(self, polygon):
		# self.get_logger().info("x_x 1: ") # -------------------------------------
		self.visualize_cell(polygon.exterior.coords[:])
		# self.get_logger().info("x_x 2: ") # -------------------------------------
		# Align longest side of the polygon to the horizontal axis
		angle = get_angle_of_longest_side_to_horizontal(polygon)
		# self.get_logger().info("x_x 3: ") # -------------------------------------
		if angle == None:
			self.get_logger().warn("Can not return polygon")
			return
		# self.get_logger().info("x_x 4: ") # -------------------------------------
		angle+=pi/2 # up/down instead of left/right
		poly_rotated = rotate_polygon(polygon, angle)
		# self.get_logger().info("x_x 5: ") # -------------------------------------
		self.get_logger().debug("Rotated polygon by %.0f: %s" % (angle*180/pi, str(poly_rotated.exterior.coords[:])))

		if self.border_drive:
			# self.get_logger().info("x_x 6: ") # -------------------------------------
			path_rotated = border_calc_path(poly_rotated, self.robot_width)
			# self.get_logger().info("x_x 7: ") # -------------------------------------
			path = rotate_points(path_rotated, -angle)
			# self.get_logger().info("x_x 8: ") # -------------------------------------
			self.drive_path(path)
			# self.get_logger().info("x_x 9: ") # -------------------------------------
		# run
		# self.get_logger().info("x_x 10: ") # -------------------------------------
		path_rotated = trapezoid_calc_path(poly_rotated, self.robot_width, self.offset, self.scale_m1, self.bStartTop)
		# self.get_logger().info("x_x 11: ") # -------------------------------------
		path = rotate_points(path_rotated, -angle)
		# self.get_logger().info("x_x 12: ") # -------------------------------------
		self.drive_path(path)
		# self.get_logger().info("x_x 13: ") # -------------------------------------
		# cleanup
		self.visualize_cell(polygon.exterior.coords[:], False)
		#self.get_logger().info("x_x 14: ") # -------------------------------------
		self.get_logger().debug("Polygon done")
		

	def private_shutdown(self):
		self.visualization_cleanup()
		"""Cancel pending task request and kill sub_node."""
		print('Canceling current sub_node task i.e. if any.')
		if self.result_future:
			future = self.goal_handle.cancel_goal_async()
			rclpy.spin_until_future_complete(self.sub_node, future)
		self.sub_node.destroy_node()
		return


def main(args=None):
	rclpy.init(args=args)
	p = MapDrive()
	try:
		rclpy.spin(p)
	except KeyboardInterrupt:
		p.get_logger().info("KeyboardInterrupt received, shutting down...")
	except Exception as e:
		p.get_logger().error(f"FATAL EXCEPTION in main loop: {e}")
		p.get_logger().error(traceback.format_exc())
	finally:
		p.private_shutdown()
		p.destroy_node()
		rclpy.shutdown()

if __name__ == '__main__':
    main()































# sudo sh free_up_space.sh
# sudo apt-get clean
# sudo apt-get autoclean
# sudo apt-get autoremove
# sudo journalctl --vacuum-time=0.1d
# rm -rf ~/.cache/thumbnails/*

#self.get_logger().info('received aruco stat: "%f" "%f" "%f" "%f" "%f" ' \
#    % (msg.data[0], msg.data[1], msg.data[2], msg.data[3], msg.data[4]))

# if you want to set parameter from code:
#param_str = Parameter('my_str', Parameter.Type.STRING, 'Set from code')
#param_int = Parameter('my_int', Parameter.Type.INTEGER, 12)
#param_double_array = Parameter('my_double_array', Parameter.Type.DOUBLE_ARRAY, [1.1, 2.2])

#def map_callback(self, msg):
	#"""Load received global costmap"""
	#print("i recieved a map occupancy ------")
	#if self.occupancy_map is None:
		#self.origin = [msg.info.origin.position.x, msg.info.origin.position.y]
		#self.height = msg.info.height
		#self.width = msg.info.width
		#self.map_res = msg.info.resolution
		#self.occupancy_map = np.reshape(msg.data, (self.height, self.width))


'''
def reorder_list(pairs):
    parent_children = {}
    for pair in pairs:
        if isinstance(pair, tuple) and len(pair) == 2:
            parent, child = pair
            parent_children.setdefault(parent, []).append(child)

    ordered_list = []
    for parent in range(len(pairs)):
        if parent not in parent_children:
            continue
        ordered_list.append(parent)
        stack = parent_children[parent][::-1]
        while stack:
            node = stack.pop()
            if node not in parent_children:
                ordered_list.append(node)
                continue
            ordered_list.extend([node]+parent_children[node][::-1])
    return ordered_list




pairs = [(0, 3), (0, 77), (1, 76), (2, 5), (3, 6), (4, 7), (7, 9), (7, 10), (7, 77), (8, 13), (9, 74), (10, 14), (10, 16), (11, 16), (12, 13), (15, 17), (16, 17), (17, 18), (17, 20), (19, 21), (21, 22), (22, 23), (23, 26), (24, 25), (24, 69), (24, 70), (25, 27), (25, 68), (26, 28), (26, 31), (27, 30), (32, 47), (33, 38), (37, 39), (37, 40), (38, 39), (39, 40), (39, 43), (40, 41), (40, 43), (42, 46), (42, 68), (46, 66), (47, 50), (48, 67), (49, 60), (50, 60), (51, 56), (55, 56), (56, 61), (60, 64), (60, 66), (63, 66), (64, 66), (65, 66), (66, 67), (70, 71), (75,)]

ordered_list = reorder_list(pairs)

print(ordered_list)

'''



