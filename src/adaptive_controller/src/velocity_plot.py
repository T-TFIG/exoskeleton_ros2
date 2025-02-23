#!/usr/bin/python3
import matplotlib.pyplot as plt
import rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
from std_msgs.msg import Float32

# Define the path to your bag folder
bag_folder = '/home/nathaphong_meng/exoskeleton_ros2/velocity_plot'

# Set up storage options and converter options
storage_options = rosbag2_py.StorageOptions(uri=bag_folder, storage_id='sqlite3')
converter_options = rosbag2_py.ConverterOptions(input_serialization_format='cdr',
                                              output_serialization_format='cdr')

# Initialize the bag reader
reader = rosbag2_py.SequentialReader()
reader.open(storage_options, converter_options)

# Get topic type mapping
topic_types = reader.get_all_topics_and_types()
type_map = {topic_type.name: topic_type.type for topic_type in topic_types}

# Initialize dictionaries to store data for both topics
data = {
    '/reference_velocity': {'timestamps': [], 'values': []},
    '/velocity_output': {'timestamps': [], 'values': []}
}

# Read the bag file messages
while reader.has_next():
    (topic, msg_data, t) = reader.read_next()
    if topic in data:
        msg = deserialize_message(msg_data, Float32)
        data[topic]['timestamps'].append(t)
        data[topic]['values'].append(msg.data)

# Plot the data if we have it
if data['/reference_velocity']['timestamps'] and data['/velocity_output']['timestamps']:
    # Convert timestamps to seconds and normalize to start at 0
    start_time = min(data['/reference_velocity']['timestamps'][0], 
                    data['/velocity_output']['timestamps'][0])
    
    for topic in data:
        data[topic]['timestamps'] = [(t - start_time) / 1e9 for t in data[topic]['timestamps']]

    # Create the plot
    plt.figure(figsize=(12, 6))
    
    # Plot both signals
    plt.plot(data['/reference_velocity']['timestamps'], 
             data['/reference_velocity']['values'], 
             'b-', label='Reference Velocity', linewidth=2)
    
    plt.plot(data['/velocity_output']['timestamps'], 
             data['/velocity_output']['values'], 
             'r--', label='Output Velocity', linewidth=2)

    # Add labels and title
    plt.title('Reference vs Output Velocity', fontsize=14)
    plt.xlabel('Time (s)', fontsize=12)
    plt.ylabel('Velocity', fontsize=12)
    plt.grid(True, linestyle='--', alpha=0.7)
    plt.legend(fontsize=10)

    # Adjust layout
    plt.tight_layout()
    
    # Show the plot
    plt.show()
else:
    print("No data found for one or both topics")