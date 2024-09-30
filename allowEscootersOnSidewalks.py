import argparse
import os
import subprocess
import xml.etree.ElementTree as ET

import sumolib


def get_options():
    """
    Command line options using the argparse library
    """
    parser = argparse.ArgumentParser(description="Allow scooters to drive on sidewalks.")
    parser.add_argument('file_path', type=str, help='Path to the sumocfg file.')
    args = parser.parse_args()
    return args


def allow_scooters(net_file, out_file):
    # Load the XML file
    tree = ET.parse(net_file)
    root = tree.getroot()

    # Iterate over all "lane" elements
    for lane in root.findall(".//lane"):
        allow_attr = lane.get('allow')

        # Check if the "allow" attribute exists
        if allow_attr:
            # Check if "pedestrian" or "bicycle" is in the "allow" attribute
            if 'pedestrian' in allow_attr or 'bicycle' in allow_attr:
                # Add "scooter" if not already present
                if 'scooter' not in allow_attr:
                    new_allow = allow_attr + ' scooter'
                    lane.set('allow', new_allow)
                    print("added scooter to the list of allowed vTypes for lane \"" + lane.get('id'))

    # Save the modified XML to a new file
    tree.write(out_file, encoding='UTF-8', xml_declaration=True)


def create_connections(net_file):
    """
    Chunks of this function have been taken from Jakob Erdmann's buildFullGraph.py, authored 2024-05-02
    """
    net = sumolib.net.readNet(net_file)
    junctions = net.getNodes()
    prefix = net_file
    if prefix.endswith(".net.xml.gz"):
        prefix = prefix[:-11]
    elif prefix.endswith(".net.xml"):
        prefix = prefix[:-8]

    con_patch = prefix + ".patch.con.xml"

    with open(con_patch, 'w') as outfc:
        sumolib.writeXMLHeader(outfc, "$Id$", "connections")
        for junction in junctions:

            incoming_edges = junction.getIncoming()
            incoming_lanes = list()
            for incoming_edge in incoming_edges:
                in_lanes = incoming_edge.getLanes()
                for in_lane in in_lanes:
                    incoming_lanes.append(in_lane)

            outgoing_edges = junction.getOutgoing()
            outgoing_lanes = list()
            for outgoing_edge in outgoing_edges:
                out_lanes = outgoing_edge.getLanes()
                for out_lane in out_lanes:
                    outgoing_lanes.append(out_lane)

            out_targets = list()

            # identify outgoing pedestrian lanes
            out_ped_lanes = list()
            for out_lane in outgoing_lanes:
                allowed = out_lane.getPermissions()
                if "pedestrian" in allowed and "passenger" not in allowed:
                    out_ped_lanes.append(out_lane)

            # identify incoming pedestrian lanes
            in_ped_lanes = list()
            for in_lane in incoming_lanes:
                allowed = in_lane.getPermissions()
                if "pedestrian" in allowed and "passenger" not in allowed:
                    in_ped_lanes.append(out_lane)

            # zipper junctions only allow for 2 conflicting connections -> only create connection between sidewalks
            in_sources = list()
            if junction.getType() == "zipper":
                in_sources = in_ped_lanes
            else:
                in_sources = incoming_lanes

            for in_lane in in_sources:
                allowed = in_lane.getPermissions()
                if junction.getType() == "zipper":
                    out_targets = out_ped_lanes
                elif "pedestrian" in allowed and "passenger" not in allowed:
                    out_targets = outgoing_lanes
                elif "passenger" in allowed and "pedestrian" not in allowed:
                    out_targets = out_ped_lanes
                else:
                    print("lane \"" + in_lane.getID() + "\" couldn't get identified. List of allowed vTypes: "
                          + str(allowed) + "\"")
                    continue

                # create connection to each target lane
                for target in out_targets:
                    outfc.write('    <connection from="%s" to="%s" fromLane="%s" toLane="%s"/>\n' % (in_lane.getEdge().getID(), target.getEdge().getID(), str(in_lane.getIndex()), str(target.getIndex())))
                    print("creating connection from \"" + in_lane.getID() + "\" to \"" + target.getID() + "\"")
        outfc.write("</connections>\n")

    NETCONVERT = sumolib.checkBinary('netconvert')
    subprocess.call([NETCONVERT,
                     '-s', net_file,
                     '-x', con_patch,
                     '-o', net_file])

    if os.path.exists(con_patch):
        os.remove(con_patch)
    else:
        print(f"{con_patch} does not exist.")


def add_escooter_vclass(route_file, out_route_file):
    tree = ET.parse(route_file)
    root = tree.getroot()
    escooter = ET.Element('vType', {    # TODO: width, height, length
        'id': "escooter",
        'vClass': "scooter",
        'emissionClass': "Energy/unknown"
    })
    print("adding new vehicle type \"escooter\"")
    root.insert(0, escooter)
    tree.write(out_route_file)


def create_new_sumocfg(sumocfg_file, net_file, rou_files):
    tree = ET.parse(sumocfg_file)
    root = tree.getroot()

    root.find('.//net-file').set('value', net_file)
    root.find('.//route-files').set('value', ",".join(rou_files))

    tree.write(os.path.join(os.path.dirname(sumocfg_file), "scooters_" + str(os.path.basename(sumocfg_file))))


def main(sumocfg_path):

    # Check if a valid sumocfg path was given
    if not os.path.isfile(sumocfg_path):
        print("Not a valid sumocfg path.")
        return

    net_file_name = ET.parse(sumocfg_path).getroot().find(".//net-file").get("value").split("/")[0]
    net_file_path = os.path.join(os.path.dirname(sumocfg_path), net_file_name)

    route_files = ET.parse(sumocfg_path).getroot().find(".//route-files").get("value").split("/")[0].split(",")
    route_path = os.path.join(os.path.dirname(sumocfg_path), route_files[0])

    # Check if a valid net path was given
    if not os.path.isfile(net_file_path):
        print("Not a valid net path.")
        return

    # Check if a valid rou path was given
    if not (os.path.isfile(route_path)):
        print("Not a valid route path.")
        return

    new_net_file_name = "scooters_" + str(os.path.basename(net_file_name))
    new_net_file_path = os.path.join(os.path.dirname(sumocfg_path), new_net_file_name)

    new_rou_file_name = "scooters_" + str(os.path.basename(route_files[0]))
    new_rou_file_path = os.path.join(os.path.dirname(sumocfg_path), new_rou_file_name)

    allow_scooters(net_file_path, new_net_file_path)

    add_escooter_vclass(route_path, new_rou_file_path)

    create_connections(new_net_file_path)

    route_files[0] = os.path.basename(new_rou_file_path)
    create_new_sumocfg(sumocfg_path, new_net_file_name, route_files)


if __name__ == "__main__":
    options = get_options()
    main(options.file_path)
