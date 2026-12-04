"""Constant-size sufficient statistics for M1 progression; no sample retention."""
class QualityStatistics:
    def __init__(self):self.rows={}
    def observe(self,row):
        key=row.get('attitude',{}).get('m1_trial');actual=row.get('actual_pose_m_rad')
        if not key or actual is None:return
        # Only six poses, count, and maximum error are needed by a_verdict().
        error=max(map(abs,row['position_error_steps']))*.000025
        if key not in self.rows:self.rows[key]=dict(samples=0,minimum=list(actual),maximum=list(actual),max_error_m=0.)
        stats=self.rows[key];stats['samples']+=1
        for i,value in enumerate(actual):stats['minimum'][i]=min(stats['minimum'][i],value);stats['maximum'][i]=max(stats['maximum'][i],value)
        stats['max_error_m']=max(stats['max_error_m'],error)
