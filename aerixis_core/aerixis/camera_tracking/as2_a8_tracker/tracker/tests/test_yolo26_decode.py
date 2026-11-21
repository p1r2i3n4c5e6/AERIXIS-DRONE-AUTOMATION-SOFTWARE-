"""Hailo six-head integration and fail-closed decoding checks (no HAT needed)."""
import json
import sys
from pathlib import Path
import tempfile
import unittest
import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src'))
import detector_models as dm

class Yolo26Tests(unittest.TestCase):
    def setUp(self):
        self.layout = [dict(stride=s, boxes=f'b{s}', scores=f's{s}') for s in (8, 16, 32)]
        self.outputs = {}
        for head in self.layout:
            n = 640 // head['stride']
            self.outputs[head['boxes']] = np.zeros((1, n, n, 4), np.float32)
            self.outputs[head['scores']] = np.full((1, n, n, 1), -80, np.float32)

    def decode(self, outputs=None):
        return dm.hailo_yolo26_to_yolo(self.outputs if outputs is None else outputs,
                                      self.layout, 640, 640, 1)

    def test_asymmetric_box_and_score_all_strides(self):
        for head in self.layout:
            self.outputs[head['boxes']][0, 2, 3] = [1, 2, 3, 6]
            self.outputs[head['scores']][0, 2, 3] = np.log(9)
        out = self.decode()
        self.assertEqual(out.shape, (5, 8400))
        picked = out[:, out[4] > .5]
        expected = np.array([[4.5*s, 4.5*s, 4*s, 8*s, .9] for s in (8, 16, 32)]).T
        np.testing.assert_allclose(picked, expected, atol=1e-5)

    def test_on_chip_sigmoid_scores_used_as_probabilities(self):
        for head in self.layout:
            head['scores_activation'] = 'sigmoid'
            self.outputs[head['scores']][:] = 0.0
            self.outputs[head['scores']][0, 2, 3] = 0.9
        out = self.decode()
        self.assertEqual(int((out[4] > .5).sum()), 3)
        np.testing.assert_allclose(out[4][out[4] > .5], 0.9, atol=1e-6)
        self.assertEqual(float(out[4].min()), 0.0)

    def test_order_independent(self):
        np.testing.assert_equal(self.decode(), self.decode(dict(reversed(list(self.outputs.items())))))

    def test_missing_extra_swapped_shapes_and_nan_rejected(self):
        for mutation in ('missing', 'extra', 'shape', 'nan'):
            with self.subTest(mutation=mutation):
                outputs = {k: v.copy() for k, v in self.outputs.items()}
                if mutation == 'missing': del outputs['b8']
                if mutation == 'extra': outputs['junk'] = outputs['b8']
                if mutation == 'shape': outputs['b8'] = outputs['s8']
                if mutation == 'nan': outputs['s8'][0, 0, 0, 0] = np.nan
                with self.assertRaises(ValueError): self.decode(outputs)

    def test_adapter_reads_every_output_and_rgb(self):
        detector = dm.HailoDetector.__new__(dm.HailoDetector)
        detector.decoder = 'yolo26_one2one'
        detector.head_layout = self.layout
        detector.input_size = (640, 640)
        detector.names = {0: 'person'}
        detector.in_info = type('Input', (), {'name': 'input'})()
        outputs = self.outputs
        class Pipeline:
            def infer(inner, values):
                np.testing.assert_array_equal(values['input'][0, 0, 0], [30, 20, 10])
                return outputs
        detector._pipeline = Pipeline()
        img = np.full((640, 640, 3), [10, 20, 30], np.uint8)
        np.testing.assert_equal(detector.run(img), self.decode())

    def test_metadata_selects_decoder_explicitly(self):
        with tempfile.TemporaryDirectory() as folder:
            path = Path(folder)
            (path / 'model.hef').write_bytes(b'test')
            (path / 'metadata.yaml').write_text('imgsz: [640, 640]\nnames:\n  0: person\nhailo_decoder: yolo26_one2one\n')
            self.assertEqual(dm.describe(path)['hailo_decoder'], 'yolo26_one2one')

    def test_single_hailo_nms_person_is_not_dropped(self):
        output=dm.hailo_nms_to_yolo([[[.25,.4,.75,.6,.9]]],640,640,1)
        detector=dm.Detector(dict(input=(640,640),names={0:'person'}))
        boxes,labels,_=detector.decode(output,1,0,0,640,640,.5)
        self.assertEqual(labels,[0])
        np.testing.assert_allclose(boxes[0],[256,160,384,480,.9],atol=1e-4)

if __name__ == '__main__': unittest.main()
