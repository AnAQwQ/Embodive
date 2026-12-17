from unittest import TestCase
from refinement import thin, recover_box


class RevisionGuards(TestCase):
    def test_low_handle_requires_geometry_and_uncertain_height(self):
        box=[10,10,120,40]
        base=dict(ok=True,grasp=dict(width=.024),estimated_object_height_m=.062)
        self.assertTrue(thin(box,base))
        self.assertFalse(thin([10,10,60,60],base))
        for change in (dict(ok=False), dict(thin_prior=True), dict(edge_height_m=.034),
                       dict(grasp=dict(width=.008)), dict(estimated_object_height_m=.035)):
            self.assertFalse(thin(box,{**base,**change}))

    def test_near_tie_must_come_from_unsupported_gripper_region(self):
        boxes=[dict(box=[465,235,630,410],score=.31),dict(box=[336,236,407,281],score=.308)]
        failure="no_supported_foreground"
        def check(first,second,reason=failure):
            return recover_box(dict(candidates=[first,second]),reason)
        a,b=boxes
        self.assertTrue(check(a,b))
        self.assertTrue(check(dict(a,box=[10,235,175,410]),b))
        self.assertFalse(check(a,b,"no_admissible_path"))
        self.assertFalse(check(a,dict(b,score=.21)))
        self.assertFalse(check(a,dict(b,box=[460,210,540,260])))
        self.assertFalse(check(dict(a,box=[320,205,409,301]),b))
        self.assertFalse(recover_box(dict(candidates=[a]),failure))
