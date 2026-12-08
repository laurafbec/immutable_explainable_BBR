from std_srvs.srv import SetBool
import rclpy
from rclpy.node import Node


from rclpy.serialization import serialize_message

from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import OccupancyGrid, Odometry
from tf2_msgs.msg import TFMessage
from std_msgs.msg import String
from sensor_msgs.msg import Image
from nav2_msgs.msg import BehaviorTreeLog
from nav_msgs.msg import Path
from action_msgs.msg import GoalStatusArray
from rcl_interfaces.msg import Log

from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSHistoryPolicy, QoSReliabilityPolicy

import rosbag2_py
from rclpy.time import Time

import os
import datetime
from .blockchain import Blockchain

from ament_index_python.packages import get_package_share_directory
import yaml

import secrets
import hashlib
import queue
import threading



class TamperProofBagRecorder(Node):

    N_HASHES_BLOCK = 225

    def __init__(self):
        super().__init__('tp_bag_recorder_srv')
      
        # QoS profiles subscription definition
        self.map_qos = QoSProfile(
          durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
          reliability=QoSReliabilityPolicy.RELIABLE,
          history=QoSHistoryPolicy.KEEP_ALL,
          depth=5)

        self.scan_qos = QoSProfile(
          durability=QoSDurabilityPolicy.VOLATILE,
          reliability=QoSReliabilityPolicy.BEST_EFFORT,
          history=QoSHistoryPolicy.KEEP_LAST,
          depth=500)

        self.odom_qos = QoSProfile(
          durability=QoSDurabilityPolicy.VOLATILE,
          reliability=QoSReliabilityPolicy.RELIABLE,
          history=QoSHistoryPolicy.KEEP_LAST,
          depth=100)

        self.cmd_vel_qos = QoSProfile(
          durability=QoSDurabilityPolicy.VOLATILE,
          reliability=QoSReliabilityPolicy.RELIABLE,
          history=QoSHistoryPolicy.KEEP_LAST,
          depth=100)

        self.tf_qos = QoSProfile(
          durability=QoSDurabilityPolicy.VOLATILE,
          reliability=QoSReliabilityPolicy.RELIABLE,
          history=QoSHistoryPolicy.KEEP_LAST,
          depth=200)

        self.camera_image_raw_qos = QoSProfile(
          durability=QoSDurabilityPolicy.VOLATILE,
          reliability=QoSReliabilityPolicy.BEST_EFFORT,
          history=QoSHistoryPolicy.KEEP_LAST,
          depth=50)

        self.amcl_pose_qos = QoSProfile(
          durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
          reliability=QoSReliabilityPolicy.RELIABLE,
          history=QoSHistoryPolicy.KEEP_LAST,
          depth=5)

        self.tf_static_qos = QoSProfile(
          durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
          reliability=QoSReliabilityPolicy.RELIABLE,
          history=QoSHistoryPolicy.KEEP_ALL
          )
        
        self.robot_description_qos = QoSProfile(
          durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
          reliability=QoSReliabilityPolicy.RELIABLE,
          history=QoSHistoryPolicy.KEEP_LAST,
          depth=5)

        self.global_costmap_costmap_qos = QoSProfile(
          durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
          reliability=QoSReliabilityPolicy.RELIABLE,
          history=QoSHistoryPolicy.KEEP_LAST,
          depth=5)

        self.local_costmap_costmap_qos = QoSProfile(
          durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
          reliability=QoSReliabilityPolicy.RELIABLE,
          history=QoSHistoryPolicy.KEEP_LAST,
          depth=5)

        self.navigate_to_pose_action = QoSProfile(
          durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
          reliability=QoSReliabilityPolicy.RELIABLE,
          history=QoSHistoryPolicy.KEEP_LAST,
          depth=5)

        self.rosout_qos = QoSProfile(
          durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
          reliability=QoSReliabilityPolicy.RELIABLE,
          history=QoSHistoryPolicy.KEEP_LAST,
          depth=1000)

        param_descriptors = [
            ('initialpose', rclpy.Parameter.Type.INTEGER),
            ('scan', rclpy.Parameter.Type.INTEGER),
            ('map', rclpy.Parameter.Type.INTEGER),
            ('odom', rclpy.Parameter.Type.INTEGER),
            ('cmd_vel', rclpy.Parameter.Type.INTEGER),
            ('amcl_pose', rclpy.Parameter.Type.INTEGER),
            ('tf', rclpy.Parameter.Type.INTEGER),
            ('tf_static', rclpy.Parameter.Type.INTEGER),
            ('robot_description', rclpy.Parameter.Type.INTEGER),
            ('rosout', rclpy.Parameter.Type.INTEGER),
            ('global_costmap/costmap', rclpy.Parameter.Type.INTEGER),
            ('local_costmap/costmap', rclpy.Parameter.Type.INTEGER),
            ('plan', rclpy.Parameter.Type.INTEGER),
            ('navigate_to_pose/_action/status', rclpy.Parameter.Type.INTEGER),
            ('camera/image_raw', rclpy.Parameter.Type.INTEGER),
            ('behavior_tree_log', rclpy.Parameter.Type.INTEGER),
        ]
    
        # Get parameters values
        self.declare_parameters(
            namespace='',
            parameters=param_descriptors
        )

        # Get parameters values
        param_names = [param[0] for param in param_descriptors]

        # Initialize an array to store parameter values
        parameter_values = {}

        # Iterate over parameter names to get and store parameter values
        for param_name in param_names:
            param_value = self.get_parameter(param_name).get_parameter_value().integer_value
            parameter_values[param_name] = param_value

        # Topics and QoS profiles definition
        self.topics_qos_profiles = {
            'initialpose': (PoseWithCovarianceStamped, 'geometry_msgs/msg/PoseWithCovarianceStamped', None, parameter_values.get('initialpose', 1)),
            'scan': (LaserScan, 'sensor_msgs/msg/LaserScan', self.scan_qos, parameter_values.get('scan', 50)),
            'map': (OccupancyGrid, 'nav_msgs/msg/OccupancyGrid', self.map_qos, parameter_values.get('map', 1)),
            'odom': (Odometry, 'nav_msgs/msg/Odometry', self.odom_qos, parameter_values.get('odom', 100)),
            'cmd_vel': (Twist, 'geometry_msgs/msg/Twist', self.cmd_vel_qos, parameter_values.get('cmd_vel', 15)),
            'amcl_pose': (PoseWithCovarianceStamped, 'geometry_msgs/msg/PoseWithCovarianceStamped', self.amcl_pose_qos, parameter_values.get('amcl_pose', 10)),
            'tf': (TFMessage, 'tf2_msgs/msg/TFMessage', self.tf_qos, parameter_values.get('tf', 1000)),
            'tf_static': (TFMessage, 'tf2_msgs/msg/TFMessage', self.tf_static_qos, parameter_values.get('tf_static', 1)),
            'robot_description': (String, 'std_msgs/msg/String', self.robot_description_qos, parameter_values.get('robot_description', 1)),
            'rosout': (Log, 'rcl_interfaces/msg/Log', self.rosout_qos, parameter_values.get('rosout', 5)),
            'global_costmap/costmap': (OccupancyGrid, 'nav_msgs/msg/OccupancyGrid', self.global_costmap_costmap_qos, parameter_values.get('global_costmap/costmap', 1)),
            'local_costmap/costmap': (OccupancyGrid, 'nav_msgs/msg/OccupancyGrid', self.local_costmap_costmap_qos, parameter_values.get('local_costmap/costmap', 10)),
            'plan': (Path, 'nav_msgs/msg/Path', None, parameter_values.get('plan', 5)),
            'navigate_to_pose/_action/status': (GoalStatusArray, 'action_msgs/msg/GoalStatusArray', self.navigate_to_pose_action, parameter_values.get('navigate_to_pose/_action/status', 1)),
            'camera/image_raw': (Image, 'sensor_msgs/msg/Image', self.camera_image_raw_qos, parameter_values.get('camera/image_raw', 15)),
            'behavior_tree_log': (BehaviorTreeLog, 'nav2_msgs/msg/BehaviorTreeLog', None, parameter_values.get('behavior_tree_log', 15))
        }

        # Record var init
        self.record = False

         # Writer object
        self.writer = rosbag2_py.SequentialWriter()

        # Service definition
        self.srv = self.create_service(SetBool, 'tp_bag_recorder_srv', self.BagRecorder_callback)

         # Set the blockchain
        self.blockchain = Blockchain()
        self.blockchain.load_blockchain_config()

        # Get the absolute file path of the .env file
        self.blockchain_config_file = os.path.join(get_package_share_directory('tamper_proof_bag_recorder'), 'config', 'params.yaml')

        self.previous_hash = self.generate_random_hash()
        self.get_logger().info("Initial nonce %s" % (self.previous_hash))

        self.hash_value_list = []

        self.topic_messages_counters = {}
        self.building_block = False

        # CAMBIO: lista de suscripciones (antes solo se guardaba la ultima y
        # al parar solo se destruia esa)
        self.subscriptions_list = []

        # CAMBIO: ultimo timestamp escrito, para garantizar timestamps
        # estrictamente crecientes (el orden de lectura del bag = orden de la cadena)
        self.last_t = 0

        # CAMBIO: checkpoints anclados en esta grabacion (se guardan en un
        # fichero junto al bag para que el verificador pueda compararlos)
        self.anchored_checkpoints = []

        # CAMBIO: traza opcional (topic, t, sha256 de los bytes) para depurar
        # la verificacion. Parametro 'trace_csv': '' = desactivada
        self.declare_parameter('trace_csv', '')
        self.trace_csv_path = self.get_parameter('trace_csv').get_parameter_value().string_value
        self.trace_file = None

        # CAMBIO: las transacciones se envian desde un hilo aparte, para que
        # el callback nunca espere a la blockchain (wait_for_transaction_receipt)
        self.anchor_queue = queue.Queue()
        self.anchor_thread = threading.Thread(target=self.anchor_worker, daemon=True)
        self.anchor_thread.start()

        # Transaction block gas estimation
        #self.block_gas_limit = self.blockchain.get_block_gas_limit()



    def BagRecorder_callback(self, request, response):

        # URI of the bag to create and the format
        timestamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%f")
        path = os.path.join(os.getcwd(), "rosbag_output")
        if not os.path.exists(path):
            os.makedirs(path)
        uri = os.path.join(path, "bag_" + timestamp)
        storage_options = rosbag2_py._storage.StorageOptions(uri=uri, storage_id='mcap')

        # Default conversion options to store the message in the serialization format the are received in
        converter_options = rosbag2_py._storage.ConverterOptions('', '')

        default_qos = 10
        
        if request.data == True:
            # CAMBIO: nonce nuevo en cada grabacion y contadores a cero, para
            # que cada bag tenga su propia cadena verificable desde su nonce
            self.previous_hash = self.generate_random_hash()
            self.topic_messages_counters = {}
            self.hash_value_list = []
            self.anchored_checkpoints = []
            self.last_t = 0
            self.uri = uri
            self.initial_nonce = self.previous_hash
            self.get_logger().info("Bag: %s" % (uri))
            self.get_logger().info("Initial nonce %s" % (self.previous_hash))
            if self.trace_csv_path:
                self.trace_file = open(self.trace_csv_path, 'w')
                self.trace_file.write("topic,t,sha256_bytes\n")

            self.record = True
            try:
                self.writer.open(storage_options, converter_options)
            except RuntimeError:
                self.get_logger().error('Failed to create database directory {}'.format(uri))

            # Topics' specification and writer's registering process
            for topic, (msg_type, type_string, qos_profile, bc_rate) in self.topics_qos_profiles.items():
                if qos_profile:
                    offered_qos_profiles = self.qos_profile_to_yaml(qos_profile)
                else:
                    offered_qos_profiles = ''
                topic_info = rosbag2_py._storage.TopicMetadata(name=topic, type=type_string, serialization_format='cdr', offered_qos_profiles=offered_qos_profiles)
                self.writer.create_topic(topic_info)

            # Topic's subscription
            for topic, (msg_type, type_string, qos_profile, bc_rate) in self.topics_qos_profiles.items():
                if qos_profile is None:
                    qos_profile = default_qos
                topic_name = topic
                # CAMBIO: raw=True -> el callback recibe los bytes CDR tal cual,
                # sin deserializar; son exactamente los bytes que se escriben en el bag
                subscription = self.create_subscription(msg_type, topic, lambda data, topic_name=topic, bc_rate=bc_rate: self.topic_callback(data, topic_name, bc_rate), qos_profile, raw=True)
                self.subscriptions_list.append(subscription)


            response.success = True
            response.message = 'Recording...'

        if request.data == False:
            self.record = False
            # CAMBIO: se destruyen todas las suscripciones, no solo la ultima
            for subscription in self.subscriptions_list:
                self.destroy_subscription(subscription)
            self.subscriptions_list = []

            self.writer = None
            try:
              del self.writer
              self.writer = rosbag2_py.SequentialWriter()
            except NameError as e:
              print(f"An object exists: {e}")

            response.success = False
            response.message = 'Not recording...'

            # CAMBIO: ya no se vuelve a hashear el ultimo mensaje (antes se
            # hasheaba dos veces y el verificador no lo replicaba). Se ancla la
            # cabeza final de la cadena, que resume todos los mensajes grabados.
            if not self.hash_value_list or self.hash_value_list[-1] != self.previous_hash:
                self.hash_value_list.append(self.previous_hash)
            self.queue_anchor()

            # Esperar a que el hilo haya enviado todas las transacciones pendientes
            self.anchor_queue.join()
            self.get_logger().info("Final chain head: %s" % (self.previous_hash))

            if self.trace_file:
                self.trace_file.close()
                self.trace_file = None

            # CAMBIO: guardar nonce y checkpoints anclados junto al bag
            self.save_integrity_file()

        return response

    # CAMBIO: envia la lista pendiente de checkpoints al hilo de anclaje
    def queue_anchor(self):
        if self.hash_value_list:
            batch = list(self.hash_value_list)
            self.anchored_checkpoints.extend(batch)
            self.anchor_queue.put(batch)
            self.hash_value_list.clear()

    # CAMBIO: hilo que envia las transacciones a la blockchain
    def anchor_worker(self):
        while True:
            batch = self.anchor_queue.get()
            try:
                self.get_logger().info("Sending transaction with %d checkpoints..." % len(batch))
                self.blockchain.store_hash_in_blockchain(batch)
            except Exception as e:
                self.get_logger().error("Anchoring failed: %s" % e)
            finally:
                self.anchor_queue.task_done()

    # CAMBIO: fichero con lo necesario para verificar el bag
    def save_integrity_file(self):
        info = {
            'rosbag_uri': self.uri,
            'initial_nonce': self.initial_nonce,
            'final_head': self.previous_hash,
            'messages_per_topic': dict(self.topic_messages_counters),
            'anchored_checkpoints': list(self.anchored_checkpoints),
        }
        with open(self.uri + '_integrity.yaml', 'w') as f:
            yaml.safe_dump(info, f, sort_keys=False)
        self.get_logger().info("Integrity file: %s_integrity.yaml" % self.uri)

    # Create QoS object from dictionary
    def create_qos_profile(properties):
        qos = QoSProfile()
        for key, value in properties.items():
            setattr(qos, key, value)
        return qos
  
    # Callbacks functions to pass the serialized message to the writer
    # CAMBIO: 'data' son los bytes serializados (raw=True), no el mensaje
    def topic_callback(self, data, topic_name, bc_rate):
        if self.record:
            try:
                if topic_name not in self.topic_messages_counters:
                  self.topic_messages_counters[topic_name] = 0

                # CAMBIO: timestamp estrictamente creciente. Con tiempo simulado
                # varios mensajes pueden tener el mismo instante; asi el orden
                # de lectura del bag coincide siempre con el orden de la cadena.
                t = max(self.get_clock().now().nanoseconds, self.last_t + 1)
                self.last_t = t

                # Los mismos bytes van al bag y a la cadena
                self.writer.write(topic_name, data, t)

                self.topic_messages_counters[topic_name] += 1

                # CAMBIO: TODOS los mensajes entran en la cadena (antes solo
                # 1 de cada bc_rate). Se hashean los bytes, sin str() ni base64.
                self.previous_hash = self.blockchain.chain_hash(self.previous_hash, topic_name, t, data)

                if self.trace_file:
                    self.trace_file.write("%s,%d,%s\n" % (topic_name, t, hashlib.sha256(data).hexdigest()))

                # CAMBIO: bc_rate ya no decide que se hashea, sino cada cuantos
                # mensajes del topic se toma la cabeza de la cadena como
                # checkpoint para anclarla en la blockchain.
                if self.topic_messages_counters[topic_name] % bc_rate == 0:
                  self.hash_value_list.append(self.previous_hash)

                # Store hash in the Blockchain network (en el hilo de anclaje)
                if len(self.hash_value_list) >= TamperProofBagRecorder.N_HASHES_BLOCK:
                    self.queue_anchor()

            except RuntimeError:
                self.get_logger().error('{} topic has not been created yet! Call create_topic first.'.format(topic_name))
        

    # Return nanoseconds from a duration
    def duration_to_node(self, duration):
        t = Time(nanoseconds=duration.nanoseconds)
        node = {}
        (node['sec'], node['nsec']) = t.seconds_nanoseconds()
        return node

    # Return yaml output from QoS profile
    def qos_profile_to_yaml(self, qos_profile):
        profile_list = []
        qos = {}
        qos['history'] = int(qos_profile.history)
        qos['depth'] = int(qos_profile.depth)
        qos['reliability'] = int(qos_profile.reliability)
        qos['durability'] = int(qos_profile.durability)
        qos['lifespan'] = self.duration_to_node(qos_profile.lifespan)
        qos['deadline'] = self.duration_to_node(qos_profile.deadline)
        qos['liveliness'] = int(qos_profile.liveliness)
        qos['liveliness_lease_duration'] = self.duration_to_node(qos_profile.liveliness_lease_duration)
        qos['avoid_ros_namespace_conventions'] = qos_profile.avoid_ros_namespace_conventions
        profile_list.append(qos)

        return yaml.dump(profile_list, sort_keys=False)

    def generate_random_hash(self):
      random_bytes = secrets.token_bytes(32)  # Generate 32 random bytes (256 bits)
      hash_value = hashlib.sha256(random_bytes).hexdigest()
      return hash_value

    
    
def main(args=None):
    rclpy.init(args=args)
    sbr = TamperProofBagRecorder()
    rclpy.spin(sbr)
    rclpy.shutdown()


if __name__ == '__main__':
    main()
