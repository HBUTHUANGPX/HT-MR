"""Parse native per-call SMPL-X batch diagnostics for offline parity checks."""

PREFIX = '[SurfaceRetarget][SMPLXBatch] '


def parse_batch_log(text):
    calls, current = [], None
    for line in text.splitlines():
        if PREFIX not in line:
            continue
        tokens = line.split(PREFIX, 1)[1].split()
        event = tokens.pop(0)
        fields = dict(token.split('=', 1) for token in tokens)
        fields = {key: value if key == 'device' else int(value) for key, value in fields.items()}
        if event == 'begin':
            if current is not None:
                raise ValueError('Previous source call has no end record')
            current = {'begin': fields, 'oom': []}
        elif current is None:
            raise ValueError('Batch event without begin record')
        elif event == 'oom':
            current['oom'].append(fields)
        elif event == 'end':
            current['end'] = fields
            if fields['oom_count'] != len(current['oom']):
                raise ValueError('OOM event count mismatch')
            if not 0 < fields['min'] <= fields['max'] <= current['begin']['effective_initial']:
                raise ValueError('Invalid successful batch sizes')
            expected = current['begin']['effective_initial']
            for oom in current['oom']:
                if oom['previous_batch'] != expected or oom['next_batch'] != max(1, expected // 2):
                    raise ValueError('Invalid runtime fallback sequence')
                expected = oom['next_batch']
            if fields['final'] != expected:
                raise ValueError('Final batch differs without an OOM event')
            # The last successful batch can be shorter than final without fallback.
            calls.append(current)
            current = None
        else:
            raise ValueError(f'Unknown batch event: {event}')
    if current is not None:
        raise ValueError('Incomplete source batch diagnostics')
    return calls
