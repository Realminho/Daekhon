USE [DB_AMR];
GO

-- Dedicated test table: keep only the agreed Lab2m row.
DELETE FROM dbo.TB_AMR WHERE amr_id <> 'Lab2m';

IF NOT EXISTS (SELECT 1 FROM dbo.TB_AMR WHERE amr_id='Lab2m')
    INSERT INTO dbo.TB_AMR (amr_id) VALUES ('Lab2m');

UPDATE dbo.TB_AMR
SET amr_docking=0,
    amr_move=0,
    amr_moving=0,
    amr_move_complete=0,
    amr_currentP=N'',
    amr_targetP=N'',
    amr_charge=0
WHERE amr_id='Lab2m';
GO

SELECT * FROM dbo.TB_AMR WHERE amr_id='Lab2m';
