"""Configure optional simulator-side evidence without changing the flight scenario."""
from pathlib import Path
import xml.etree.ElementTree as ET


def configure_audit(server_config, library, directory):
    library = Path(library).resolve(strict=True)
    tree = ET.parse(server_config)
    plugins = tree.getroot().find('plugins')
    wrench = plugins.find("plugin[@name='gz::sim::systems::ApplyLinkWrench']")
    if wrench is None:
        raise ValueError('Wrench audit requires ApplyLinkWrench')
    # Priority tags use Gazebo's reserved prefix (accepted by libsdformat).
    ET.SubElement(wrench, 'gz:system_priority').text = '-10'
    audit = ET.SubElement(plugins, 'plugin', entity_name='*', entity_type='world',
                          filename=str(library), name='pregme::WrenchAudit')
    ET.SubElement(audit, 'gz:system_priority').text = '-9'
    ET.SubElement(audit, 'output').text = str(directory / 'wrench_audit.csv')
    path = directory / 'audit_server.config'
    tree.write(path, encoding='utf-8', xml_declaration=True)
    return path
