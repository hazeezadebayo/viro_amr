#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from visualization_msgs.msg import InteractiveMarker, InteractiveMarkerControl, Marker, MenuEntry
from interactive_markers.interactive_marker_server import InteractiveMarkerServer
from geometry_msgs.msg import Pose, Point
from geometry_msgs.msg import PointStamped  # clicked_point verisi için
import yaml
from std_srvs.srv import Trigger
import time
import threading
import os

'''
What you can do with Visualizer:
Add a new node with Rviz2 publish point.
When you right click on the node and you can delete the edge or node.
With interact in Rviz2 you can drag nodes and change their position.
'''


class InteractiveMarkers(Node):

    def __init__(self):
        super().__init__('interactive_markers_node')
        self.server = InteractiveMarkerServer(self, "interactive_marker_server")
        self.node_positions = {}  # Node pozisyonlarını saklamak için
        self.yaml_file_path = '/home/viro_ws/src/viro/viro_panel_plugin/config/fleet_mngr.yaml'
        self.last_modified_time = None
        self.load_yaml_and_create_markers()

        # clicked_point topic'ine abone ol
        self.clicked_point_subscriber = self.create_subscription(
            PointStamped,
            '/clicked_point',
            self.clicked_point_callback,
            10)

        # Kenarları ekle
        self.create_edge_markers()

        # YAML değişikliklerini kontrol et
        threading.Thread(target=self.yaml_change_checker).start()

    def yaml_change_checker(self):
        while rclpy.ok():
            time.sleep(1)  # Her saniyede bir kontrol et
            self.check_for_yaml_changes()

    def load_yaml_and_create_markers(self):
        max_retries = 5
        success = False  # Başarı durumu için bir flag
        for attempt in range(max_retries):
            try:
                with open(self.yaml_file_path, 'r') as file:
                    self.data = yaml.safe_load(file)
                    if not self.data or 'itinerary' not in self.data:
                        raise ValueError("YAML file is missing the 'itinerary' key or is empty.")
                    success = True
                    break  # Başarılı olduysa döngüden çık
            except Exception as e:
                self.get_logger().error(f"Failed to load or parse YAML file (attempt {attempt + 1}): {e}")
                if attempt < max_retries - 1:
                    time.sleep(1)  # Kısa bir süre bekleyip yeniden dene
                else:
                    self.get_logger().error("Max retries reached. Unable to load YAML file.")
                    return False  # Başarısızlık durumunda False döndür

        if success:
            # Başarıyla yüklendiyse markerları oluştur
            for node in self.data['itinerary']:
                loc_id = node['loc_id']
                x, y, z, w = node['coordinate']

                pose = Pose()
                pose.position.x = x
                pose.position.y = y
                pose.orientation.z = z
                pose.orientation.w = w

                self.node_positions[loc_id] = pose.position
                self.create_interactive_marker(loc_id, pose)
            return True  # Başarı durumunda True döndür

        return False  # Genel başarısızlık durumunda False döndür

    def check_for_yaml_changes(self):
        current_modified_time = os.path.getmtime(self.yaml_file_path)
        if self.last_modified_time is None:
            self.last_modified_time = current_modified_time

        if current_modified_time != self.last_modified_time:
            self.get_logger().info("YAML file has changed. Checking for updates...")
            self.last_modified_time = current_modified_time
            if self.load_yaml_and_create_markers():  # YAML yüklemesi başarılıysa
                self.update_edges()

    def create_interactive_marker(self, name, pose):
        int_marker = InteractiveMarker()
        int_marker.header.frame_id = "map"
        int_marker.name = name
        int_marker.pose = pose
        int_marker.scale = 0.5

        # Marker olarak bir kutu oluştur
        box_marker = Marker()
        box_marker.type = Marker.CUBE
        box_marker.scale.x = 0.1
        box_marker.scale.y = 0.1
        box_marker.scale.z = 0.1
        box_marker.color.r = 0.0
        box_marker.color.g = 1.0
        box_marker.color.b = 0.0
        box_marker.color.a = 1.0

        # Marker için hareket kontrolü ekle (X-Y düzleminde)
        move_control = InteractiveMarkerControl()
        move_control.orientation.w = 1.0
        move_control.orientation.x = 0.0
        move_control.orientation.y = 1.0
        move_control.orientation.z = 0.0
        move_control.interaction_mode = InteractiveMarkerControl.MOVE_PLANE
        move_control.always_visible = True
        move_control.markers.append(box_marker)
        int_marker.controls.append(move_control)

        # Y ekseni etrafında döndürme kontrolü ekle
        rotate_control = InteractiveMarkerControl()
        rotate_control.orientation.w = 1.0
        rotate_control.orientation.x = 0.0
        rotate_control.orientation.y = 1.0
        rotate_control.orientation.z = 0.0
        rotate_control.interaction_mode = InteractiveMarkerControl.ROTATE_AXIS
        int_marker.controls.append(rotate_control)

        # Node ismini göstermek için text marker ekle
        text_marker = Marker()
        text_marker.type = Marker.TEXT_VIEW_FACING
        text_marker.text = name
        text_marker.pose.position.x = 0.1
        text_marker.pose.position.z = 0.3
        text_marker.scale.z = 0.15  # Font boyutunu ayarlayın
        text_marker.color.r = 0.0  # Siyah renk
        text_marker.color.g = 0.0  # Siyah renk
        text_marker.color.b = 0.0  # Siyah renk
        text_marker.color.a = 1.0

        text_control = InteractiveMarkerControl()
        text_control.always_visible = True
        text_control.markers.append(text_marker)
        int_marker.controls.append(text_control)

        # Sağ tıklama menüsü ekle
        menu_control = InteractiveMarkerControl()
        menu_control.interaction_mode = InteractiveMarkerControl.MENU
        int_marker.controls.append(menu_control)

        edge_menu_id = 1
        if name in self.data['graph']:
            for connection in self.data['graph'][name]:
                edge_node = connection[0]
                delete_entry = MenuEntry()
                delete_entry.id = edge_menu_id
                delete_entry.title = f"Sil {name} -> {edge_node}"
                delete_entry.command = f"delete_edge_{name}_{edge_node}"  # Komutu burada string olarak atıyoruz
                delete_entry.command_type = MenuEntry.FEEDBACK
                int_marker.menu_entries.append(delete_entry)
                edge_menu_id += 1

        # Menü öğesi oluştur - Node'u Sil
        delete_entry = MenuEntry()
        delete_entry.id = edge_menu_id
        delete_entry.title = "Node'u Sil"
        delete_entry.command = "delete_marker"  # Komutu burada string olarak atıyoruz
        delete_entry.command_type = MenuEntry.FEEDBACK
        int_marker.menu_entries.append(delete_entry)

        self.server.insert(int_marker, feedback_callback=self.marker_feedback_callback)
        self.server.applyChanges()

    def create_edge_markers(self):
        # Tüm kenarları oluştur ve sunucuya ekle
        for edge_start, connections in self.data['graph'].items():
            for connection in connections:
                edge_end = connection[0]
                self.create_edge_marker(edge_start, edge_end)

    def create_edge_marker(self, edge_start, edge_end):
        if edge_start in self.node_positions and edge_end in self.node_positions:
            # Kenar için InteractiveMarker oluştur
            int_marker = InteractiveMarker()
            int_marker.header.frame_id = "map"
            int_marker.name = f"{edge_start}_to_{edge_end}"
            int_marker.scale = 0.5

            # Çizgi Marker'ı oluştur
            line_marker = Marker()
            line_marker.type = Marker.LINE_STRIP
            line_marker.scale.x = 0.01  # Çizgi kalınlığı
            line_marker.color.r = 1.0
            line_marker.color.g = 0.0
            line_marker.color.b = 0.0
            line_marker.color.a = 1.0

            start_point = self.node_positions[edge_start]
            end_point = self.node_positions[edge_end]

            line_point_start = Point()
            line_point_start.x = start_point.x
            line_point_start.y = start_point.y
            line_point_start.z = 0.1  # Z ekseni sabit

            line_point_end = Point()
            line_point_end.x = end_point.x
            line_point_end.y = end_point.y
            line_point_end.z = 0.1  # Z ekseni sabit

            line_marker.points.append(line_point_start)
            line_marker.points.append(line_point_end)

            # Marker'ı InteractiveMarkerControl'e ekle
            line_control = InteractiveMarkerControl()
            line_control.always_visible = True
            line_control.markers.append(line_marker)
            int_marker.controls.append(line_control)

            # Sağ tıklama menüsü ekle
            menu_control = InteractiveMarkerControl()
            menu_control.interaction_mode = InteractiveMarkerControl.MENU
            int_marker.controls.append(menu_control)

            # Menü öğesi oluştur
            delete_entry = MenuEntry()
            delete_entry.id = 1
            delete_entry.title = "Sil"
            delete_entry.command = "delete_edge"
            delete_entry.command_type = MenuEntry.FEEDBACK
            int_marker.menu_entries.append(delete_entry)

            # InteractiveMarker'ı sunucuya ekle
            self.server.insert(int_marker, feedback_callback=self.marker_feedback_callback)

        self.server.applyChanges()

    def update_edges(self):
        # Tüm kenarları ve markerları sil
        self.server.clear()

        # YAML'den markerları yeniden yükle
        self.load_yaml_and_create_markers()
        
        # Kenarları yeniden oluştur
        self.create_edge_markers()
        
        # Değişiklikleri uygulayın
        self.server.applyChanges()
        self.get_logger().info("Markers and edges have been updated.")

    def clicked_point_callback(self, msg):
        # Yeni bir node eklemek için clicked_point topic'inden veri al
        node_name = f"node_{len(self.node_positions) + 1}"
        pose = Pose()
        pose.position = msg.point
        pose.orientation.w = 1.0

        self.node_positions[node_name] = pose.position

        # Yeni marker oluştur
        self.create_interactive_marker(node_name, pose)

        # YAML dosyasına yeni node'u ekle
        self.update_yaml(node_name, pose.position)

        # Kenarları güncelle
        self.update_edges()

        self.get_logger().info(f"New node '{node_name}' added at: X={pose.position.x}, Y={pose.position.y}, Z={pose.position.z}")

    def delete_marker_callback(self, feedback):
        # Marker'ı veya kenarı silme işlemi
        marker_name = feedback.marker_name
        if feedback.menu_entry_id == 1:  # "Sil" komutu
            if marker_name in self.node_positions:
                # Nod silindiğinde, YAML dosyasından ve kenarlardan da sil
                self.delete_node_from_yaml(marker_name)
                self.delete_edges_from_yaml(marker_name)
                del self.node_positions[marker_name]
                self.server.erase(marker_name)
                self.server.applyChanges()
                self.update_edges()  # Kenarları güncelle
                self.get_logger().info(f"Marker '{marker_name}' and associated edges deleted.")

                
    def delete_node_from_yaml(self, marker_name):
        # Node'u YAML dosyasından sil
        self.data['itinerary'] = [node for node in self.data['itinerary'] if node['loc_id'] != marker_name]
        with open(self.yaml_file_path, 'w') as file:
            yaml.dump(self.data, file)

    def delete_edges_from_yaml(self, marker_name):
        # Node'u içeren tüm kenarları YAML dosyasından sil
        if 'graph' in self.data:
            new_graph = {}
            for key, edges in self.data['graph'].items():
                new_edges = [edge for edge in edges if edge[0] != marker_name]
                if key != marker_name and new_edges:
                    new_graph[key] = new_edges

            self.data['graph'] = new_graph
            

            with open(self.yaml_file_path, 'w') as file:
                yaml.dump(self.data, file)
                
    def marker_feedback_callback(self, feedback):
        if feedback.event_type == feedback.MENU_SELECT:
            menu_id = feedback.menu_entry_id
            marker_name = feedback.marker_name
            
            # Menü öğelerinin ID'lerini kontrol edin
            for connection in self.data['graph'].get(marker_name, []):
                edge_node = connection[0]
                # Menü ID'sine göre ilgili kenarı sil
                if menu_id == self.generate_edge_menu_id(marker_name, edge_node):
                    self.delete_edge_from_yaml(marker_name, edge_node)
                    self.update_edges()
                    self.get_logger().info(f"Edge {marker_name} -> {edge_node} deleted.")
                    return
            
            # Son ID ise nodu silmek için kullanılır
            if menu_id == len(self.data['graph'].get(marker_name, [])) + 1:
                self.delete_marker_callback(feedback)

        elif feedback.event_type == feedback.MOUSE_UP:  # Marker bırakıldığında güncelle
            # Z ekseni hareketini sıfırlamak için pozisyonu güncelle
            feedback.pose.position.z = 0.0
            # Node pozisyonunu güncelle
            self.node_positions[feedback.marker_name] = feedback.pose.position

            # YAML dosyasını güncelle
            self.update_yaml(feedback.marker_name, feedback.pose.position)

            # Kenarları güncelle
            self.update_edges()

            self.server.setPose(feedback.marker_name, feedback.pose)
            self.server.applyChanges()

            # Yeni pozisyonu logla
            self.get_logger().info(f"Marker '{feedback.marker_name}' moved to: X={feedback.pose.position.x}, Y={feedback.pose.position.y}, Z={feedback.pose.position.z}")


    def generate_edge_menu_id(self, marker_name, edge_node):
        for index, connection in enumerate(self.data['graph'].get(marker_name, [])):
            if connection[0] == edge_node:
                return index + 1
        return None  # Eğer edge_node bulunamazsa None döner

    # Kenarı YAML dosyasından sil
    def delete_edge_from_yaml(self, edge_start, edge_end):
        if edge_start in self.data['graph']:
            self.data['graph'][edge_start] = [edge for edge in self.data['graph'][edge_start] if edge[0] != edge_end]
            if not self.data['graph'][edge_start]:
                del self.data['graph'][edge_start]  # Eğer kenarlar boşsa key'i sil
            with open(self.yaml_file_path, 'w') as file:
                yaml.dump(self.data, file)

    def update_yaml(self, marker_name, new_position, new_orientation=None):
        # YAML dosyasını güncelle
        node_exists = False
        for node in self.data['itinerary']:
            if node['loc_id'] == marker_name:
                node['coordinate'][0] = new_position.x
                node['coordinate'][1] = new_position.y
                if new_orientation:
                    node['coordinate'][2] = new_orientation.z
                    node['coordinate'][3] = new_orientation.w
                node_exists = True
                break

        if not node_exists:
            # Yeni bir node ekle
            new_node = {
                'loc_id': marker_name,
                'coordinate': [
                    new_position.x, 
                    new_position.y, 
                    new_orientation.z if new_orientation else 0.0, 
                    new_orientation.w if new_orientation else 1.0
                ],  # z ve w sabit değerler
                'fleet_id': 'kullar',  # Varsayılan fleet_id
                'description': 'checkpoint'  # Varsayılan description
            }
            self.data['itinerary'].append(new_node)

        # Güncellenmiş veriyi YAML dosyasına yaz
        with open(self.yaml_file_path, 'w') as file:
            yaml.dump(self.data, file)
                


def main(args=None):
    rclpy.init(args=args)
    node = InteractiveMarkers()
    rclpy.spin(node)
    rclpy.shutdown()

if __name__ == '__main__':
    main()
