import rclpy
from rclpy.node import Node

import hashlib
import yaml

import rosbag2_py

from .blockchain import Blockchain


# CAMBIOS respecto a la version anterior:
#  - Se recalcula la cadena con TODOS los mensajes del bag, no solo los muestreados.
#  - Se hashean los bytes tal y como estan en el bag (no se deserializa nada):
#    son exactamente los mismos bytes que hasheo el grabador.
#  - Se reconstruyen los checkpoints con la misma regla que el grabador
#    (cada bc_rate mensajes de cada topic + la cabeza final).
#  - Se COMPARAN con lo anclado: con el fichero <bag>_integrity.yaml y/o con
#    el contrato de la blockchain. Antes solo se imprimian los hashes.
#  - Se informa del primer checkpoint que no coincide (localiza la alteracion).

class BagReaderChainedProofs(Node):

    TOPICS = [
        'initialpose', 'scan', 'map', 'odom', 'cmd_vel', 'amcl_pose', 'tf',
        'tf_static', 'robot_description', 'rosout', 'global_costmap/costmap',
        'local_costmap/costmap', 'plan', 'navigate_to_pose/_action/status',
        'camera/image_raw', 'behavior_tree_log',
    ]

    def __init__(self):
        super().__init__('bag_reader_chained_proofs')

        self.declare_parameter('rosbag_uri', '')
        self.declare_parameter('initial_nonce', '')
        # Fichero generado por el grabador (<bag>_integrity.yaml). Si se indica,
        # de el se toman el bag, el nonce y los checkpoints anclados.
        self.declare_parameter('integrity_file', '')
        # 'none': no consultar la blockchain; 'last': solo la cabeza final;
        # 'all': todos los checkpoints
        self.declare_parameter('check_on_chain', 'last')
        # Traza opcional (topic, t, sha256 de los bytes) para comparar con la del grabador
        self.declare_parameter('trace_csv', '')
        for topic in self.TOPICS:
            self.declare_parameter(topic, 1)

        self.rates = {topic: self.get_parameter(topic).get_parameter_value().integer_value
                      for topic in self.TOPICS}

        self.uri = self.get_parameter('rosbag_uri').get_parameter_value().string_value
        self.previous_hash = self.get_parameter('initial_nonce').get_parameter_value().string_value
        self.check_on_chain = self.get_parameter('check_on_chain').get_parameter_value().string_value
        self.trace_csv_path = self.get_parameter('trace_csv').get_parameter_value().string_value
        integrity_file = self.get_parameter('integrity_file').get_parameter_value().string_value

        self.recorded_checkpoints = None
        self.recorded_final_head = None
        if integrity_file:
            with open(integrity_file, 'r') as f:
                info = yaml.safe_load(f)
            # Si se indica el fichero de integridad, manda sobre rosbag_uri e
            # initial_nonce (evita verificar por error otro bag con otro nonce)
            self.uri = info['rosbag_uri']
            self.previous_hash = info['initial_nonce']
            self.get_logger().info("Integrity file: %s" % (integrity_file))
            self.recorded_checkpoints = info.get('anchored_checkpoints')
            self.recorded_final_head = info.get('final_head')

        self.get_logger().info("URI: %s" % (self.uri))
        self.get_logger().info("Initial nonce: %s" % (self.previous_hash))

        self.blockchain = Blockchain()

    def read_rosbag(self):
        storage_options, converter_options = self.get_rosbag_options(self.uri, storage_id='mcap')
        reader = rosbag2_py.SequentialReader()
        reader.open(storage_options, converter_options)

        trace = open(self.trace_csv_path, 'w') if self.trace_csv_path else None
        if trace:
            trace.write("topic,t,sha256_bytes\n")

        counters = {}
        checkpoints = []
        n_messages = 0

        while reader.has_next():
            (topic, data, t) = reader.read_next()
            # Sin deserializar: 'data' son los bytes guardados en el bag
            n_messages += 1
            counters[topic] = counters.get(topic, 0) + 1

            self.previous_hash = self.blockchain.chain_hash(self.previous_hash, topic, t, data)

            if trace:
                trace.write("%s,%d,%s\n" % (topic, t, hashlib.sha256(data).hexdigest()))

            rate = self.rates.get(topic, 1) or 1
            if counters[topic] % rate == 0:
                checkpoints.append(self.previous_hash)

        # La cabeza final se ancla siempre al parar la grabacion
        if not checkpoints or checkpoints[-1] != self.previous_hash:
            checkpoints.append(self.previous_hash)

        if trace:
            trace.close()

        self.get_logger().info("Messages read: %d" % n_messages)
        self.get_logger().info("Recomputed final head: %s" % self.previous_hash)
        self.get_logger().info("Recomputed checkpoints: %d" % len(checkpoints))

        ok = True

        # 1) Comparacion local con lo que registro el grabador
        if self.recorded_checkpoints is not None:
            if self.recorded_final_head and self.recorded_final_head != self.previous_hash:
                ok = False
                self.get_logger().error("Final head does NOT match the recorder's: %s" % self.recorded_final_head)
            first_bad = next((i for i, (a, b) in enumerate(zip(checkpoints, self.recorded_checkpoints)) if a != b), None)
            if first_bad is not None:
                ok = False
                self.get_logger().error("First mismatching checkpoint: #%d of %d" % (first_bad, len(checkpoints)))
            elif len(checkpoints) != len(self.recorded_checkpoints):
                ok = False
                self.get_logger().error("Checkpoint count differs: recomputed %d, recorded %d"
                                        % (len(checkpoints), len(self.recorded_checkpoints)))

        # 2) Comparacion con la blockchain
        if self.check_on_chain in ('last', 'all'):
            to_check = checkpoints if self.check_on_chain == 'all' else checkpoints[-1:]
            for i, cp in enumerate(to_check):
                block = self.blockchain.check_proof_exists(cp)
                if block == 0:
                    ok = False
                    idx = i if self.check_on_chain == 'all' else len(checkpoints) - 1
                    self.get_logger().error("Checkpoint #%d not found on the blockchain: %s" % (idx, cp))
                    break

        if ok:
            self.get_logger().info("VERIFICATION OK: the bag matches the anchored chain")
        else:
            self.get_logger().error("VERIFICATION FAILED")

    def get_rosbag_options(self, path, storage_id, serialization_format='cdr'):
        storage_options = rosbag2_py.StorageOptions(uri=path, storage_id=storage_id)
        converter_options = rosbag2_py.ConverterOptions(input_serialization_format=serialization_format, output_serialization_format=serialization_format)
        return storage_options, converter_options


def main(args=None):
    rclpy.init(args=args)
    sbr = BagReaderChainedProofs()
    sbr.read_rosbag()
    sbr.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
