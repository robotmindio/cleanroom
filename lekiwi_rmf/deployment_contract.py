"""Readiness requirements published by the resolved managed bringup."""

import json
import os
from pathlib import Path

from lekiwi_rmf.robot_data import _write_record, verify


def admit_managed_bringup(topology, *, observations):
    """Refuse unsupported installed data and publish exactly the nodes this launch needs."""
    path = os.environ.get('LEKIWI_DEPLOYMENT_CONTRACT')
    if not path:
        return
    domain = int(os.environ.get('ROS_DOMAIN_ID', '') or '0')
    report = verify(Path.home(), domain=domain, sim=topology.sim, required=(), thorough=False)
    if not report['healthy']:
        raise RuntimeError(f'installed robot data requires offline preparation: {report}')
    stores = ['task_journal']
    if topology.visual_slam:
        stores.append('spatial_memory')
    if observations:
        stores.append('observations')
    _write_record(Path(path), {
        'pid': os.getpid(), 'domain': domain, 'stores': stores,
        'exploration': topology.visual_slam and not (topology.static_map or topology.start_rmf),
    })


def read_contract(path, pid):
    contract = json.loads(Path(path).read_text())
    if not isinstance(contract, dict):
        raise ValueError('launch readiness contract must be a JSON object')
    stores = contract.get('stores')
    if (contract.get('pid') != pid or type(contract.get('domain')) is not int
            or contract['domain'] != int(os.environ.get('ROS_DOMAIN_ID', '') or '0')
            or type(contract.get('exploration')) is not bool or not isinstance(stores, list)
            or any(not isinstance(store, str) for store in stores) or len(stores) != len(set(stores))
            or not {'task_journal'} <= set(stores) <= {'task_journal', 'spatial_memory', 'observations'}):
        raise ValueError('launch readiness contract is invalid or belongs to another process')
    return contract
