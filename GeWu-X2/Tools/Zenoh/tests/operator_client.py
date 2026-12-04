"""WebSocket operator requests for probes; ROS remains a state observer."""

from contextlib import closing
import json

from websocket import create_connection


def request_operator(url, command, **parameters):
    with closing(create_connection(url, timeout=5)) as connection:
        if command != 'status' and 'episode_id' not in parameters:
            connection.send(json.dumps({'command': 'status'}))
            state = json.loads(connection.recv())
            if not state.get('success'):
                raise RuntimeError(state.get('message', 'operator status failed'))
            parameters['episode_id'] = state['episode_id']
        connection.send(json.dumps({'command': command, **parameters}))
        response = json.loads(connection.recv())
        if not isinstance(response, dict) or type(response.get('success')) is not bool:
            raise ValueError('invalid operator response')
        return response
